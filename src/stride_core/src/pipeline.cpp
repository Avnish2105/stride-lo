// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/pipeline.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Geometry>

#include "stride_core/util/parallel.hpp"

namespace stride {

namespace {

using WallClock = std::chrono::steady_clock;

double msSince(WallClock::time_point t0)
{
  return std::chrono::duration<double, std::milli>(WallClock::now() - t0).count();
}

}  // namespace

Pipeline::Pipeline(
  const Config & cfg, const Extrinsics & ext, std::shared_ptr<const KinematicModel> kinematics)
: cfg_(cfg),
  ext_(ext),
  T_lidar_base_(ext.T_base_lidar.inverse()),
  validator_(cfg),
  clock_(cfg.clock),
  imu_(cfg),
  joints_(static_cast<std::size_t>(cfg.limits.joint_buffer)),
  graph_(cfg),
  witnesses_(static_cast<std::size_t>(cfg.witness.count),
    GraphOdomBuffer(static_cast<std::size_t>(cfg.limits.witness_buffer), cfg.witness.timeout)),
  deskew_odom_(cfg),
  deskew_odom_pose_(cfg.deskew.translation == "odom_pose"),
  self_(cfg, ext, std::move(kinematics)),
  pre_(cfg),
  cloud_(static_cast<std::size_t>(cfg.limits.max_registration_points)),
  deskew_(cfg, ext),
  cov_(cfg, cloud_),
  seed_model_(cfg, ext),
  map_(cfg),
  reg_(cfg, static_cast<std::size_t>(cfg.limits.max_registration_points)),
  gate_(cfg.gate, cfg.range.max),
  bias_(cfg),
  motion_bias_(cfg),
  sm_(cfg),
  emitter_(cfg, static_cast<std::size_t>(cfg.limits.max_registration_points), ext.T_base_lidar),
  long_map_(cfg),
  long_gate_(cfg),
  scan_offset_(fromSec(cfg.scan.time_offset)),
  imu_offset_(fromSec(cfg.imu.time_offset)),
  residuals_(static_cast<std::size_t>(cfg.integrity.residual_window)),
  timings_(static_cast<std::size_t>(cfg.limits.timing_window))
{
  initParallel();
}

// ---------------------------------------------------------------------------------- inputs

void Pipeline::addImu(const ImuSample & s_in, TimeNs arrival)
{
  if (!cfg_.imu.enabled) {return;}
  ImuSample s = s_in;
  s.t += imu_offset_;                      // imu.time_offset
  if (!imu_.push(s)) {
    ++diag_.imu_rejected;
    return;
  }
  clock_.noteImu(s.t, arrival);
}

void Pipeline::addJoints(const JointSample & s)
{
  if (!joints_.push(s)) {++diag_.joints_rejected;}
}

void Pipeline::addGraphOdom(const GraphOdomSample & s)
{
  if (!graph_.push(s)) {++diag_.graph_rejected;}
}

void Pipeline::addDeskewOdom(const GraphOdomSample & s)
{
  if (!deskew_odom_.push(s)) {++diag_.graph_rejected;}
}

void Pipeline::addWitness(int source, const GraphOdomSample & s)
{
  if (source < 0 || source >= static_cast<int>(witnesses_.size()) ||
    !witnesses_[static_cast<std::size_t>(source)].push(s))
  {
    ++diag_.graph_rejected;
  }
}

void Pipeline::addNodeRequest(TimeNs t) {emitter_.addRequest(t);}

void Pipeline::addPtpOffset(TimeNs t, double offset_s) {clock_.notePtpOffset(t, offset_s);}

Pipeline::Coverage Pipeline::coverage(TimeNs scan_end) const
{
  if (!cfg_.imu.enabled || imu_.empty()) {return Coverage::READY;}
  scan_end += scan_offset_;                // LiDAR clock -> IMU clock (scan.time_offset)
  const auto & last = imu_.ring().back();
  if (last.te >= scan_end) {return Coverage::READY;}
  if (scan_end - last.t > fromSec(cfg_.imu.lost_timeout)) {return Coverage::READY;}   // lost
  return Coverage::WAIT;
}

// --------------------------------------------------------------------------------- process

const ScanResult & Pipeline::process(const RawScan & scan_in, TimeNs arrival)
{
  RawScan scan = scan_in;                  // view (pointer + size): no copy of the points
  scan.t0 += scan_offset_;
  const auto t_wall = WallClock::now();
  res_ = ScanResult{};
  just_lost_ = false;
  ++diag_.scans;
  res_.num_raw = static_cast<int>(scan.size);
  res_.t_start = scan.t0;
  res_.t_ref = scan.t0;

  auto finish = [&]() -> const ScanResult & {
      emitter_.answerRequests(res_.factors);   // request mode: everything decidable now
      res_.state = sm_.state();
      res_.chain_id = chain_id_;
      res_.timings.total = msSince(t_wall);
      timings_.push(res_.timings.total);
      fillDiagnostics();
      return res_;
    };

  // ---- S0: validation and time
  auto t0 = WallClock::now();
  const ScanCheck chk = validator_.check(scan);
  if (chk.t_scan_end > 0) {clock_.noteLidar(chk.t_scan_end, arrival);}
  if (chk.clock_fault) {clock_.reportFault(scan.t0);}
  const bool clock_ok = clock_.evaluate(scan.t0);
  diag_.dropped_scans += static_cast<std::uint64_t>(chk.dropped_scans);
  res_.num_valid = chk.num_valid;
  res_.t_end = chk.t_end;
  res_.timings.validate = msSince(t0);
  if (chk.reason != RejectReason::NONE) {
    reject(chk.reason, false);
    return finish();
  }
  if (!clock_ok) {
    reject(RejectReason::CLOCK_UNSTABLE, false);
    return finish();
  }
  const TimeNs t_s = scan.t0;
  const TimeNs t_e = chk.t_end;
  emitter_.noteProcessed(t_e);   // requests up to t_e are decided when this call finishes

  // ---- IMU status for this scan
  // imu.enabled false is declared LiDAR-only operation (I65), not an IMU that was lost.
  const bool lidar_only = !cfg_.imu.enabled;
  const bool imu_on = cfg_.imu.enabled && !imu_.empty();
  const bool imu_lost = !imu_on || (t_e - imu_.latestStamp() > fromSec(cfg_.imu.lost_timeout));
  bool use_imu_deskew = false;
  std::uint32_t scan_flags = 0;
  if (lidar_only) {
    scan_flags |= flags::LIDAR_ONLY;
  } else if (imu_lost) {
    scan_flags |= flags::IMU_MISSING | flags::DESKEW_FALLBACK | flags::GYRO_GATE_DISABLED;
  } else if (imu_.covers(t_s, t_e) && imu_.maxGap(t_s, t_e) <= cfg_.imu.gap_max) {
    use_imu_deskew = true;
  } else {
    scan_flags |= flags::DESKEW_FALLBACK;
  }
  if (cfg_.imu.enabled && !bias_.calibrated()) {scan_flags |= flags::BIAS_UNCALIBRATED;}

  // ---- reference time: a pending graph-node request inside the scan, else the scan end.
  // Requests that arrive after this scan are answered from its FrameRecord (I23).
  TimeNs t_ref = t_e;
  if (emitter_.requestMode()) {
    TimeNs tr = 0;
    // A request up to the tolerance outside the scan is answered from it, but the scan is
    // registered at a time inside its span: past the scan end the IMU need not cover t_ref yet,
    // and deskew fell back to constant velocity and the gyro check was skipped, both silently
    // (GrandTour: 10 of 15 rotation false accepts, up to 3.9 deg; DECISIONS I48). The emitter
    // moves the pose to the request time with the scan's motion model.
    if (emitter_.firstRequestIn(t_s, t_e, tr)) {t_ref = std::clamp(tr, t_s, t_e);}
  }
  res_.t_ref = t_ref;
  res_.scan_end_ms = toSec(t_e - t_ref) * 1e3;
  res_.imu_head_ms = imu_.empty() ? 0.0 : toSec(imu_.ring().back().te - t_ref) * 1e3;

  // ---- S1 + S2: self-filter, range gate, adaptive voxel, downsampling
  t0 = WallClock::now();
  if (!self_.prepare(t_s, t_e, joints_)) {
    scan_flags |= flags::JOINTS_MISSING;
    ++diag_.joints_missing_scans;
  }
  res_.timings.self_filter = msSince(t0);
  t0 = WallClock::now();
  const PreprocessStats pst = pre_.run(scan, t_ref, self_, cloud_);
  res_.timings.downsample = msSince(t0);
  res_.num_filtered = pst.num_self;
  res_.num_registration = pst.num_registration;
  res_.voxel_size = pst.voxel;
  res_.near_fraction = pst.near_fraction;
  if (pst.blocked) {
    scan_flags |= flags::SENSOR_BLOCKED;
    ++diag_.blocked_scans;
  }
  if (static_cast<int>(cloud_.size()) < cfg_.gicp.min_points) {
    reject(RejectReason::TOO_FEW_REG_POINTS, false);
    return finish();
  }
  if (sm_.state() == HealthState::LOST) {sm_.onScanWhileLost(t_ref);}
  const bool recovering = sm_.state() == HealthState::RECOVERING;

  // ---- S5: seed
  t0 = WallClock::now();
  SeedResult seed;
  if (has_prev_) {
    seed = seed_model_.predict(t_prev_, t_ref, T_prev_, imu_, !imu_lost, bias_.bias(), graph_, lo_vel_);
    if (seed.graph_gated) {++diag_.graph_gated;}
  } else {
    seed.flags = flags::SEED_FALLBACK | flags::SEED_NO_GRAPH | flags::SEED_IDENTITY;
  }
  res_.timings.seed = msSince(t0);

  // ---- S3: continuous-time deskew
  t0 = WallClock::now();
  const Vec3 w_fallback = lo_vel_.valid ? lo_vel_.w_lidar : Vec3::Zero();
  v_deskew_ = seed.v_deskew;
  const DeskewMode mode = deskew_.prepare(imu_, use_imu_deskew, t_s, t_e, t_ref, bias_.bias(),
    seed.v_deskew, w_fallback);
  if (deskew_odom_pose_ && mode != DeskewMode::DISABLED) {
    // base positions of graph odometry over the scan (deskew.translation odom_pose): only when
    // the graph seeded this scan's translation (its poses passed the seed gate)
    const bool own = !deskew_odom_.empty();
    const GraphOdomBuffer & src = own ? deskew_odom_ : graph_;
    if (own || (seed.translation_from_graph && !seed.translation_from_twist)) {
      const TimeNs a = std::min(t_s, t_ref);
      const TimeNs b = std::max(t_e, t_ref);
      constexpr std::size_t n = Deskewer::kProfile;
      std::array<double, n> pt{};
      std::array<Vec3, n> pd{};
      SE3 G_ref, G;
      bool ok = b > a && src.poseAt(t_ref, G_ref);
      const SO3 R_lb = T_lidar_base_.so3();
      for (std::size_t k = 0; ok && k < n; ++k) {
        const TimeNs t = a + (b - a) * static_cast<TimeNs>(k) / static_cast<TimeNs>(n - 1);
        ok = src.poseAt(t, G);
        pt[k] = toSec(t - t_ref);
        pd[k] = R_lb * (G_ref.so3().inverse() * (G.translation() - G_ref.translation()));
      }
      if (ok) {deskew_.setTranslationProfile(pt.data(), pd.data(), n);}
    }
  }
  if (mode == DeskewMode::FALLBACK && !lidar_only) {
    ++diag_.deskew_fallbacks;
    scan_flags |= flags::DESKEW_FALLBACK;   // never silently: the Σ terms key on the flag (I48)
  }
  deskew_.apply(cloud_, cfg_.threads.num_threads);
  res_.timings.deskew = msSince(t0);

  // ---- S4: per-point covariances
  t0 = WallClock::now();
  res_.num_line_points = static_cast<int>(cov_.compute(cloud_));
  res_.timings.covariance = msSince(t0);
  if (res_.num_line_points > 0) {
    res_.num_registration = static_cast<int>(cloud_.size());
    if (static_cast<int>(cloud_.size()) < cfg_.gicp.min_points) {
      reject(RejectReason::TOO_FEW_REG_POINTS, false);
      return finish();
    }
  }

  // ---- S6..S9 by state
  if (sm_.state() == HealthState::INIT) {
    handleInit(t_ref, seed, pst.median_range, !imu_lost);
  } else {
    handleTracking(t_ref, seed, pst.median_range, !imu_lost, recovering, scan_flags | seed.flags);
  }
  return finish();
}

// --------------------------------------------------------------------------------- helpers

void Pipeline::reject(RejectReason reason, bool)
{
  res_.verdict = Verdict::REJECT;
  res_.reason = reason;
  last_reject_t_ = res_.t_ref;
  ++diag_.rejected;
  ++diag_.reject_reasons[static_cast<std::size_t>(reason)];
  emitter_.noteReject();
  const HealthState before = sm_.state();
  const TimeNs t = res_.t_ref;
  if (before == HealthState::TRACKING || before == HealthState::DEGRADED) {
    sm_.onVerdict(Verdict::REJECT, t);
    if (sm_.state() == HealthState::LOST) {
      just_lost_ = true;
      if (long_map_.enabled()) {flushLongMap(false, t);}
    }
  } else if (before == HealthState::LOST) {
    sm_.onScanWhileLost(t);
  }
  if (sm_.state() == HealthState::RECOVERING && sm_.recoveryExpired(t)) {
    sm_.toInit();
    warm_init_ = true;
  }
}

static bool jointsStillAt(const TimeRing<JointSample> & joints, const Config & cfg, TimeNs t)
{
  if (!cfg.standstill.use_joints || joints.empty()) {return true;}
  if (t - joints.back().t > fromSec(cfg.self_filter.joints_timeout)) {return false;}
  double speed = 0.0;
  if (!jointBlockSpeed(joints, t, fromSec(cfg.standstill.block_duration), speed)) {return false;}
  return speed < cfg.standstill.joint_vel_max;
}

static bool gyroStillAt(const ImuBuffer & imu, const Config & cfg, const Vec3 & bias, TimeNs t)
{
  if (!cfg.imu.enabled || imu.empty()) {return true;}
  Vec3 g, a;
  if (imu.mean(t - fromSec(cfg.standstill.block_duration), t, g, a) == 0) {return false;}
  return (g - bias).norm() < cfg.standstill.gyro_max;
}

double Pipeline::effectiveGate() const
{
  // Correspondences go to Gaussian voxel means, which lie up to about a voxel away from any
  // single point on the same surface: never gate tighter than that.
  return std::max(gate_.tau(), cfg_.gate.voxel_floor * map_.fine().leaf_size());
}

void Pipeline::startChain(TimeNs t_ref)
{
  chain_id_ = static_cast<std::uint64_t>(t_ref);
  emitter_.startChain(chain_id_);
  if (long_map_.enabled()) {
    flushLongMap(false, t_ref);
    has_pp_ = false;
  }
}

void Pipeline::handleInit(TimeNs t_ref, const SeedResult & seed, double median_range,
  bool imu_usable)
{
  const auto t0 = WallClock::now();
  res_.verdict = Verdict::SKIPPED;
  ++diag_.skipped;

  if (warm_init_) {
    // DECISIONS D3: after a chain break keep bias/gravity, new map at the predicted pose.
    SE3 T = has_prev_ ? seed.T_seed : SE3();
    // I77: keep the old map and place the new chain by a solve against it. Placement only: the
    // chain breaks as before, so this solve never becomes a factor. Its checks are the INIT-map
    // ones (half the inlier threshold) plus the tracking residual check; failing them, or a
    // kept-map re-INIT that did not lead to tracking, gives today's fresh map.
    const std::uint64_t tracked = diag_.accepted + diag_.degraded;
    bool kept = false;
    if (cfg_.recovery.keep_map && has_prev_ &&
      !(last_reinit_kept_ &&
      tracked - tracked_at_reinit_ < static_cast<std::uint64_t>(cfg_.recovery.keep_map_min_scans)))
    {
      if (map_.needsRebin(res_.voxel_size)) {map_.rebin(res_.voxel_size);}
      const AlignResult a = reg_.align(map_, cloud_, seed.T_seed, effectiveGate(), median_range,
        cfg_.recovery.gate, cfg_.recovery.coarse_iters);
      const double ratio = a.num_points ? static_cast<double>(a.num_inliers) / a.num_points : 0.0;
      const double med = residuals_.size() ? residuals_.median() : 0.0;
      kept = a.converged && a.numerical_ok && !a.blowup && a.num_points > 0 &&
        ratio >= cfg_.recovery.keep_map_inlier_scale * cfg_.integrity.inlier_min &&
        (med <= 0.0 || a.residual_rms <= cfg_.integrity.residual_ratio_max * med);
      ++diag_.reinit_place_attempts;
      diag_.reinit_place_inlier_ratio = ratio;
      diag_.reinit_place_inlier_needed = cfg_.recovery.keep_map_inlier_scale * cfg_.integrity.inlier_min;
      diag_.reinit_place_residual_ratio = med > 0.0 ? a.residual_rms / med : 0.0;
      diag_.reinit_place_converged = a.converged && a.numerical_ok && !a.blowup;
      if (kept) {T = a.T;}
    }
    last_reinit_kept_ = kept;
    tracked_at_reinit_ = tracked;
    if (kept) {
      ++diag_.reinit_kept;
    } else {
      map_.reset(res_.voxel_size);
    }
    map_.insert(cloud_, T, t_ref);
    T_last_insert_ = T;
    has_insert_ = true;
    T_prev_ = T;
    t_prev_ = t_ref;
    has_prev_ = true;
    warm_init_ = false;
    init_map_built_ = true;
    has_vel_anchor_ = false;
    has_gate_anchor_ = false;
    lo_vel_.gate_valid = false;
    gate_.reset();
    residuals_.clear();
    startChain(t_ref);
    sm_.toTracking(t_ref);
    terms_.clear();   // anchor: fixed variance (debug terms)
    const FrameRecord & rec = recordFrame(t_ref, T, Mat6::Identity() * kAnchorVariance);
    if (!emitter_.requestMode()) {emitter_.emitNewest(rec, cloud_, res_.voxel_size, res_.factors);}
    res_.pose_valid = true;
    res_.T_odom_lidar = T_align_ * T;
    res_.T_odom_base = res_.T_odom_lidar * T_lidar_base_;
    res_.map_updated = true;
    res_.timings.registration = msSince(t0);
    return;
  }

  if (!init_map_built_) {
    // cold start, first usable scan: INIT map in the frame of this scan
    map_.reset(res_.voxel_size);
    map_.insert(cloud_, SE3(), t_ref);
    T_init_first_ = SE3();
    T_prev_ = SE3();
    t_prev_ = t_ref;
    has_prev_ = true;
    init_map_built_ = true;
    init_start_ = t_ref;
    init_still_run_ = false;
    motion_bias_.reset();
    bias_.closeWindow();
    res_.map_updated = true;
    return;
  }

  // cold INIT: register against the INIT map to collect standstill evidence
  AlignResult a = reg_.align(map_, cloud_, seed.T_seed, effectiveGate(), median_range,
    cfg_.gate.max, cfg_.gicp.coarse_iters);
  res_.timings.registration = msSince(t0);
  res_.iterations_coarse = a.iterations_coarse;
  res_.iterations_fine = a.iterations_fine;
  res_.num_orientation_rejected = a.num_orientation_rejected;
  const double inlier_ratio = a.num_points ? static_cast<double>(a.num_inliers) / a.num_points : 0.0;
  res_.inlier_ratio = inlier_ratio;
  const bool use_imu = cfg_.imu.enabled && imu_usable;
  // Cold INIT while moving (DECISIONS I76): after init.moving_after without a standstill, the
  // INIT map follows the robot and bias + gravity come from motion. Before that, as before.
  // A still stretch of init.moving_restart restarts the clock (I78/I79), so a pause before a
  // transient (settling, standing up) does not start a moving INIT inside it, while the single
  // still scans of a slow walk do not hold it off.
  bool moving = cfg_.init.moving_after > 0.0 &&
    toSec(t_ref - init_start_) >= cfg_.init.moving_after;
  // the single-scan INIT map is sparse: hold it with half the tracking inlier threshold
  if (!a.converged || !a.numerical_ok || a.blowup ||
    inlier_ratio < 0.5 * cfg_.integrity.inlier_min)
  {
    if (use_imu && cfg_.init.moving_after > 0.0) {motion_bias_.skipStep(t_prev_, t_ref, imu_);}
    if (moving) {lo_vel_.valid = false;}
    init_still_run_ = false;
    // the robot moved away from the INIT map: start the INIT map again from this scan
    map_.reset(res_.voxel_size);
    map_.insert(cloud_, SE3(), t_ref);
    T_prev_ = SE3();
    t_prev_ = t_ref;
    bias_.closeWindow();
    return;
  }
  const SE3 T = a.T;
  const SE3 d = T_prev_.inverse() * T;
  const double g = cfg_.standstill.gross_factor;
  const bool lo_still = d.translation().norm() < g * cfg_.standstill.lo_motion_max &&
    angleOf(d) < g * cfg_.standstill.lo_rot_max_deg * kDegToRad;
  const bool still = lo_still && jointsStillAt(joints_, cfg_, t_ref) &&
    gyroStillAt(imu_, cfg_, bias_.bias(), t_ref);
  bool ready = bias_.update(still, t_prev_, t_ref, use_imu ? &imu_ : nullptr, T);
  if (cfg_.init.moving_after > 0.0) {
    if (!still) {
      init_still_run_ = false;
    } else {
      if (!init_still_run_) {
        init_still_run_ = true;
        init_still_from_ = t_prev_;   // the stretch starts with this scan's step
      }
      if (toSec(t_ref - init_still_from_) >= cfg_.init.moving_restart) {
        init_start_ = t_ref;
        motion_bias_.reset();
        moving = false;
      }
    }
  }
  // densify the INIT map while standing (the robot is still, poses are consistent). Not while
  // moving: those scans are deskewed before the bias is known, and a persistent map would keep
  // them (as D3, the map grows from tracking once INIT has finished).
  const bool good = inlier_ratio >= cfg_.integrity.inlier_min;
  if (still) {
    map_.insert(cloud_, T, t_ref);
    res_.map_updated = true;
  }
  // Motion evidence, collected from the first step so that it is ready at moving_after. LO
  // rotation steps in the IMU frame against the raw gyro: LO -> IMU only (hard rule 1).
  bool motion_ready = false;
  const double dt = toSec(t_ref - t_prev_);
  if (cfg_.init.moving_after > 0.0 && dt > 0.0) {
    if (!use_imu) {
      motion_ready = moving;   // nothing to estimate: the INIT map is enough
    } else if (good) {
      const SO3 R_li = ext_.T_lidar_imu.so3();
      motion_ready = motion_bias_.addStep(t_prev_, t_ref, R_li.inverse() * d.so3() * R_li, imu_);
    } else {
      motion_bias_.skipStep(t_prev_, t_ref, imu_);
    }
  }
  LoVelocity v_step;
  if (dt > 0.0) {
    v_step.v_lidar = d.translation() / dt;
    v_step.w_lidar = d.so3().log() / dt;
    v_step.valid = true;
    v_step.t0 = t_prev_;
    v_step.t1 = t_ref;
  }
  if (moving) {lo_vel_ = v_step;}   // seed and deskew of the next INIT scan follow the motion
  const bool from_motion = !ready && moving && motion_ready;
  if (from_motion && use_imu) {
    bias_.setFromMotion(motion_bias_.bias(),
      motion_bias_.hasGravity() ? &motion_bias_.gravityUp() : nullptr);
  }
  ready = ready || from_motion;
  T_prev_ = T;
  t_prev_ = t_ref;
  // INIT poses live in the INIT-map frame: the output odom frame exists once INIT completes
  // (finishInit fixes T_align_), so no pose is reported before that.
  if (ready) {
    finishInit(t_ref, T);
    if (from_motion) {
      lo_vel_ = v_step;   // moving: the first tracking seed continues the motion
      diag_.moving_init = true;
    }
    res_.pose_valid = true;
  }
}

void Pipeline::finishInit(TimeNs t_ref, const SE3 & T_current)
{
  // Output odom frame: gravity aligned (roll/pitch from the standstill accelerometer mean),
  // yaw 0, origin at the base. Only the debug odometry sees it (factors are relative), so the
  // INIT map stays in its own frame and T_align_ maps internal poses to output poses.
  SO3 R_odom_base;
  if (bias_.hasGravity()) {
    const Vec3 up_base =
      ((ext_.T_base_lidar.so3() * ext_.T_lidar_imu.so3()) * bias_.gravityUp()).normalized();
    // minimal rotation taking up_base onto +z (no yaw)
    const Vec3 axis = up_base.cross(Vec3::UnitZ());
    const double s = axis.norm();
    const double c = std::clamp(up_base.dot(Vec3::UnitZ()), -1.0, 1.0);
    if (s > 1e-9) {
      R_odom_base = SO3::exp(axis / s * std::atan2(s, c));
    } else if (c < 0.0) {
      R_odom_base = SO3::exp(Vec3(M_PI, 0.0, 0.0));
    }
  }
  const SE3 T_odom_lidar0 = SE3(R_odom_base, Vec3::Zero()) * ext_.T_base_lidar;
  T_align_ = T_odom_lidar0 * T_current.inverse();
  T_last_insert_ = T_current;
  has_insert_ = true;
  T_prev_ = T_current;
  t_prev_ = t_ref;
  has_prev_ = true;
  lo_vel_ = LoVelocity{};
  lo_vel_.valid = true;   // standing still
  has_vel_anchor_ = false;
  has_gate_anchor_ = false;
  clock_.setBaseline();
  gate_.reset();
  residuals_.clear();
  startChain(t_ref);
  sm_.toTracking(t_ref);
  terms_.clear();   // anchor: fixed variance (debug terms)
  const FrameRecord & rec = recordFrame(t_ref, T_current, Mat6::Identity() * kAnchorVariance);
  if (!emitter_.requestMode()) {emitter_.emitNewest(rec, cloud_, res_.voxel_size, res_.factors);}
  res_.T_odom_lidar = T_align_ * T_current;
  res_.T_odom_base = res_.T_odom_lidar * T_lidar_base_;
}

Pipeline::Verdicts Pipeline::evaluate(
  const AlignResult & a, const SeedResult & seed, TimeNs t_ref, bool imu_usable, bool recovering,
  std::uint32_t scan_flags)
{
  Verdicts out;
  out.flags = scan_flags;
  auto fail = [&](RejectReason r) {
      out.verdict = Verdict::REJECT;
      out.reason = r;
      return out;
    };
  if (!a.numerical_ok) {return fail(RejectReason::NUMERICAL);}
  if (a.blowup) {return fail(RejectReason::SOLVER_BLOWUP);}
  if (!a.converged) {return fail(RejectReason::NOT_CONVERGED);}
  const double inlier_ratio = a.num_points ? static_cast<double>(a.num_inliers) / a.num_points : 0.0;
  if (inlier_ratio < cfg_.integrity.inlier_min) {return fail(RejectReason::LOW_INLIERS);}
  if (static_cast<int>(residuals_.size()) >= cfg_.integrity.residual_warmup) {
    const double med = residuals_.median();
    if (med > 0.0 && a.residual_rms > cfg_.integrity.residual_ratio_max * med) {
      return fail(RejectReason::RESIDUAL);
    }
  }
  const bool gyro_gate = !(scan_flags & flags::GYRO_GATE_DISABLED) && imu_usable;
  // LiDAR-only by design keeps the normal limits; the tightening is for a lost IMU (I3)
  const double scale = (gyro_gate || (scan_flags & flags::LIDAR_ONLY)) ? 1.0 :
    cfg_.integrity.imu_lost_plausibility_scale;
  if (has_prev_) {
    const SE3 d = T_prev_.inverse() * a.T;
    const double dt = std::max(toSec(t_ref - t_prev_), 1e-3);
    if (gyro_gate) {
      SO3 dR_imu;
      res_.gyro_dt = toSec(t_ref - t_prev_);
      res_.gyro_dev_deg = -2.0;
      if (!imu_.relativeRotation(t_prev_, t_ref, bias_.bias(), dR_imu)) {
        out.flags |= flags::GYRO_GATE_DISABLED;   // not evaluable: say so, do not pass silently (I48)
      } else {
        const SO3 R_li = ext_.T_lidar_imu.so3();
        const SO3 dR_gyro = R_li * dR_imu * R_li.inverse();
        res_.gyro_dev_deg = angleOf(d.so3().inverse() * dR_gyro) * kRadToDeg;
        double lim_deg = cfg_.integrity.gyro_rot_max_deg;
        if (last_reject_t_ > t_prev_ && cfg_.integrity.gyro_gap_scale > 0.0) {
          // the interval spans rejected scans: the gap factor's rotation sigma grows with it
          // (cov.gap_rot_deg_per_s, I46), so may the tolerance (see config)
          lim_deg += cfg_.integrity.gyro_gap_scale * cfg_.cov.gap_rot_deg_per_s *
            std::max(toSec(t_ref - t_prev_) - cfg_.scan.period, 0.0);
        }
        if (angleOf(d.so3().inverse() * dR_gyro) > lim_deg * kDegToRad) {
          return fail(RejectReason::GYRO_MISMATCH);
        }
      }
    }
    if (d.translation().norm() / dt > cfg_.integrity.v_max * scale ||
      angleOf(d) / dt > cfg_.integrity.w_max * scale)
    {
      return fail(RejectReason::IMPLAUSIBLE_MOTION);
    }
  }
  if (!recovering) {
    // RECOVERING seeds span seconds; the wide gate is the point there (DECISIONS I13)
    auto beyond = [&](const SE3 & T_s) {
        const SE3 dev = T_s.inverse() * a.T;
        return dev.translation().norm() > cfg_.integrity.seed_dev_trans * scale ||
               angleOf(dev) > cfg_.integrity.seed_dev_rot_deg * kDegToRad * scale;
      };
    if (beyond(seed.T_seed)) {
      // a graph pose jump inside this interval seeds the solve far off; if LO's own velocity
      // predicts the solve, treat the scan as fallback-seeded (config: seed_dev_lo_check)
      bool rescued = false;
      if (cfg_.integrity.seed_dev_lo_check && seed.translation_from_graph && lo_vel_.valid &&
        has_prev_)
      {
        const SE3 T_lo = T_prev_ * SE3(seed.delta.so3(), lo_vel_.v_lidar * toSec(t_ref - t_prev_));
        rescued = !beyond(T_lo);
      }
      if (!rescued) {return fail(RejectReason::SEED_DEVIATION);}
      out.flags |= flags::SEED_FALLBACK | flags::SEED_NO_GRAPH;
    }
  }
  Eigen::LLT<Mat6> llt(a.H);
  if (!a.H.allFinite() || llt.info() != Eigen::Success) {return fail(RejectReason::NUMERICAL);}

  if (a.degeneracy.num_degenerate > 0) {
    out.flags |= flags::DEGENERATE;
    out.verdict = Verdict::DEGRADED;
  }
  if (scan_flags & (flags::SENSOR_BLOCKED | flags::DESKEW_FALLBACK)) {out.verdict = Verdict::DEGRADED;}
  return out;
}

void Pipeline::handleTracking(
  TimeNs t_ref, const SeedResult & seed, double median_range, bool imu_usable, bool recovering,
  std::uint32_t scan_flags)
{
  auto t0 = WallClock::now();
  if (recovering) {sm_.onRecoveryAttempt(t_ref);}
  const double coarse_gate = recovering ? cfg_.recovery.gate : cfg_.gate.max;
  const int coarse_iters = recovering ? cfg_.recovery.coarse_iters : cfg_.gicp.coarse_iters;
  const double tau = effectiveGate();
  const AlignResult a = reg_.align(map_, cloud_, seed.T_seed, tau, median_range,
    coarse_gate, coarse_iters);
  res_.timings.registration = msSince(t0);
  res_.iterations_coarse = a.iterations_coarse;
  res_.iterations_fine = a.iterations_fine;
  res_.num_orientation_rejected = a.num_orientation_rejected;
  res_.gate = tau;
  res_.inlier_ratio = a.num_points ? static_cast<double>(a.num_inliers) / a.num_points : 0.0;
  res_.residual_rms = a.residual_rms;
  res_.num_degenerate = a.degeneracy.num_degenerate;
  res_.eigenvalues = a.degeneracy.eigenvalues;
  {
    const SE3 dev = seed.T_seed.inverse() * a.T;
    res_.seed_dev_trans = dev.translation().norm();
    res_.seed_dev_rot_deg = angleOf(dev) * kRadToDeg;
    res_.max_step_trans = a.max_step_trans;
    res_.max_step_rot_deg = a.max_step_rot * kRadToDeg;
    if (has_prev_) {
      const SE3 Tb_inv = T_lidar_base_.inverse();
      res_.solve_step_base = logRT(Tb_inv * (T_prev_.inverse() * a.T) * T_lidar_base_);
      res_.seed_step_base = logRT(Tb_inv * (T_prev_.inverse() * seed.T_seed) * T_lidar_base_);
      res_.step_dt = toSec(t_ref - t_prev_);
    }
  }

  t0 = WallClock::now();
  const Verdicts v = evaluate(a, seed, t_ref, imu_usable, recovering, scan_flags);
  res_.timings.integrity = msSince(t0);
  res_.flags = v.flags;
  if (v.verdict == Verdict::REJECT) {
    // resolution only (voxel.rebin_on_reject): the map otherwise stays at the old leaf while
    // the scans' voxel drifts on, and the reject run cannot end on its own
    if (cfg_.voxel.rebin_on_reject && map_.needsRebin(res_.voxel_size)) {map_.rebin(res_.voxel_size);}
    reject(v.reason, true);
    return;
  }

  // ---------------- accepted (ACCEPT / DEGRADED)
  if (recovering) {
    // Found again after a long gap: the wide-gate match may lock onto a similar-looking place
    // (seed error grows with the gap; 6.7 m along a degenerate axis after an 11 s clock fault,
    // measured). Keep tracking, but do not bridge the gap with a factor (DECISIONS I38).
    const bool long_gap = has_prev_ && t_ref - t_prev_ > fromSec(cfg_.recovery.max_bridge);
    sm_.toTracking(t_ref);
    emitter_.noteRecovery();
    if (long_gap) {
      sm_.noteChainBreak();
      startChain(t_ref);
    }
  }
  SE3 T = a.T;

  // Old-map guard (persistent map, DECISIONS I56). Before touch(): "old" = not matched or
  // inserted for map.ttl, i.e. content today's map would no longer hold. When a scan leans on
  // it, solve again on young content only; the factor keeps T (anchoring to the old map is
  // the point) and Σ covers the gap. Young-only solve failed: fixed floor.
  bool old_used = false, guard_failed = false;
  double guard_t = 0.0, guard_r = 0.0;
  if (map_.persistent() && cfg_.map.guard_old_share > 0.0 && a.converged && a.num_inliers > 0) {
    const TimeNs young_from = t_ref - fromSec(cfg_.map.ttl);
    const int old_n = reg_.countOldInliers(map_.fine(), young_from);
    res_.old_share = static_cast<double>(old_n) / a.num_inliers;
    if (res_.old_share > cfg_.map.guard_old_share) {
      old_used = true;
      const auto tg = WallClock::now();
      // fine stage only, from T: converges in a few iterations; directions the young content
      // cannot see are reset to the seed as in the main solve (I5), so the gap stays honest
      const AlignResult y = reg_.align(map_, cloud_, seed.T_seed, tau, median_range,
        coarse_gate, 0, young_from, &T);
      const double y_ratio = y.num_points ? static_cast<double>(y.num_inliers) / y.num_points : 0.0;
      if (y.converged && y.numerical_ok && !y.blowup && y_ratio >= cfg_.integrity.inlier_min) {
        const SE3 gap = y.T.inverse() * T;
        guard_t = gap.translation().norm();
        guard_r = angleOf(gap);
        res_.guard_dev_m = guard_t;
        res_.guard_dev_deg = guard_r * kRadToDeg;
      } else {
        guard_failed = true;
      }
      res_.timings.extra_solves += msSince(tg);
    }
  }
  map_.touch(cloud_, T, t_ref);

  // covariance (docs/DESIGN.md "Covariance model", DECISIONS I4)
  const double dof = std::max(1, a.num_inliers - 6);
  const double sigma2 = a.sum_weighted_maha / dof;
  // debug decomposition (types/sigma_terms.hpp): every step below is mirrored on terms_
  const bool tm = sigma_terms_on_;
  terms_.clear();
  Mat6 cov_lidar = registrationCovariance(a.H, a.degeneracy, sigma2, cfg_, tm ? &terms_ : nullptr);
  if (v.flags & (flags::DESKEW_FALLBACK | flags::SENSOR_BLOCKED | flags::IMU_MISSING |
    flags::GYRO_GATE_DISABLED))
  {
    cov_lidar *= cfg_.cov.fallback_scale;
    if (tm) {terms_.multiply(sigma_term::M_FALLBACK);}
  }
  // Deskew without the gyro (constant LO twist) cannot follow a trotting body's roll/pitch
  // oscillation inside a scan: 25-40 mrad rotation errors per factor on rough terrain with a
  // 1.5 s IMU dropout (bag fault suite, DECISIONS I35). Keep the translation, drop the claim.
  if (v.flags & flags::DESKEW_FALLBACK) {
    const double s = cfg_.cov.fallback_rot_sigma;
    cov_lidar.topLeftCorner<3, 3>() += s * s * Mat3::Identity();
    if (tm) {terms_.addRot(sigma_term::FB_ROT, 1.0);}
  }
  if (v.flags & flags::LIDAR_ONLY) {
    cov_lidar *= cfg_.lidar_only.sigma_scale;
    const double s = cfg_.lidar_only.rot_sigma;
    cov_lidar.topLeftCorner<3, 3>() += s * s * Mat3::Identity();
    if (tm) {
      terms_.multiply(sigma_term::M_LIDAR_ONLY);
      terms_.addRot(sigma_term::LO_ROT, 1.0);
    }
  }
  // Condition-dependent inflation (DECISIONS I46; defaults leave Σ unchanged).
  // LO-velocity translation seed although graph odometry is available: the fallback loop.
  if ((v.flags & flags::SEED_NO_GRAPH) && !graph_.empty()) {
    cov_lidar *= cfg_.cov.seed_fallback_scale;
    if (tm) {terms_.multiply(sigma_term::M_SEED_FALLBACK);}
  }
  // Rotation during the scan: from LO's own registered step (not the gyro, hard rule 1),
  // as the angle per scan period.
  if (tm && has_prev_) {   // recorded even with rate 0, so a calibration can switch it on
    const double dt = std::max(toSec(t_ref - t_prev_), cfg_.scan.period);
    const double theta = angleOf(T_prev_.inverse() * T) * cfg_.scan.period / dt;
    terms_.addRot(sigma_term::RATE_R, theta * theta);
    terms_.addTrans(sigma_term::RATE_T, theta * theta);
  }
  if (has_prev_ && (cfg_.cov.rate_rot > 0.0 || cfg_.cov.rate_trans > 0.0)) {
    const double dt = std::max(toSec(t_ref - t_prev_), cfg_.scan.period);
    const double theta = angleOf(T_prev_.inverse() * T) * cfg_.scan.period / dt;
    const double sr = cfg_.cov.rate_rot * theta;
    const double st = cfg_.cov.rate_trans * theta;
    cov_lidar.topLeftCorner<3, 3>() += sr * sr * Mat3::Identity();
    cov_lidar.bottomRightCorner<3, 3>() += st * st * Mat3::Identity();
  }
  // Translation consistency with graph odometry over the same interval, also while the graph
  // seed is gated (the gate trusts LO when the two disagree). One of them is wrong and STRIDE
  // cannot tell which: cover the difference (DECISIONS I49; GrandTour: single scans 50-250 mm
  // off while GT and the robot estimator agreed). Translation only, only ever inflates.
  // Generalised to rotation and to optional witness sources (DECISIONS I55): the largest
  // difference over all sources above its floor is covered.
  bool graph_inflated = false;
  bool resolved = false;
  if (has_prev_) {
    const SE3 d_lo = T_prev_.inverse() * T;
    double cover_t = 0.0, cover_r = 0.0;
    const double rot_min = cfg_.cov.graph_check_rot_min_deg * kDegToRad;
    // the source that disagrees most (relative to the floors): the re-solve starts at its pose
    double best_score = 0.0;
    SE3 d_best;
    bool best_rot = false, best_trans = false;
    // can_start: may this source start the re-solve? Graph odometry that consumes STRIDE's
    // factors may not (I75): along a weak axis its drift would come back as STRIDE's pose.
    auto compare = [&](const GraphOdomBuffer & buf, bool use_rot, bool use_trans, bool is_graph,
        bool can_start) {
        SE3 Ga, Gb;
        if (buf.empty() || !buf.poseAt(t_prev_, Ga) || !buf.poseAt(t_ref, Gb)) {return;}
        const SE3 d_w = T_lidar_base_ * (Ga.inverse() * Gb) * T_lidar_base_.inverse();
        const double et = (d_lo.translation() - d_w.translation()).norm();
        const double er = angleOf(d_lo.so3().inverse() * d_w.so3());
        if (is_graph) {res_.graph_dev_m = et;}
        if (use_trans) {res_.witness_dev_m = std::max(res_.witness_dev_m, et);}
        if (use_rot) {res_.witness_dev_deg = std::max(res_.witness_dev_deg, er * kRadToDeg);}
        if (use_trans && cfg_.cov.graph_check_min > 0.0 && et > cfg_.cov.graph_check_min) {
          cover_t = std::max(cover_t, et);
        }
        if (use_rot && rot_min > 0.0 && er > rot_min) {cover_r = std::max(cover_r, er);}
        const double score = std::max(
          use_trans && cfg_.cov.graph_check_min > 0.0 ? et / cfg_.cov.graph_check_min : 0.0,
          use_rot && rot_min > 0.0 ? er / rot_min : 0.0);
        if (can_start && score > 1.0 && score > best_score) {
          best_score = score;
          d_best = d_w;
          best_rot = use_rot && rot_min > 0.0;
          best_trans = use_trans && cfg_.cov.graph_check_min > 0.0;
        }
      };
    compare(graph_, true, true, true, cfg_.witness.graph_independent);
    for (std::size_t i = 0; i < witnesses_.size(); ++i) {
      compare(witnesses_[i], cfg_.witness.use_rot[i] != 0.0, cfg_.witness.use_trans[i] != 0.0, false,
        true);
    }
    // Moving-object re-solve (I57, opt-in). The witness only picks the start and, through the
    // tight gate, which points take part; the value is LiDAR's (hard rule 1, user decision).
    // a witness step faster than the robot can move is broken, not evidence of a moving object
    const double dt_w = std::max(toSec(t_ref - t_prev_), 1e-3);
    const bool plausible = d_best.translation().norm() / dt_w <= cfg_.integrity.v_max &&
      angleOf(d_best) / dt_w <= cfg_.integrity.w_max;
    if (cfg_.witness.resolve && best_score > 1.0 && plausible) {
      const auto tr = WallClock::now();
      const SE3 T_w = T_prev_ * d_best;
      // Start at the witness, but along axes the re-solve cannot see keep LiDAR's own value (the
      // main solve T, as I5 keeps the seed there), never the witness's (I75).
      const AlignResult r = reg_.align(map_, cloud_, T, cfg_.witness.resolve_gate, median_range,
        coarse_gate, 0, std::numeric_limits<std::int64_t>::min(), &T_w);
      // At most resolve_max_degenerate unobservable directions: along one, the value is the
      // main solve's (I75) and Σ is wide (degeneracy.sigma_*); floor + ceiling
      // alone match anywhere horizontally (2-3 directions) and are refused.
      bool ok = r.converged && r.numerical_ok && !r.blowup && r.num_points > 0 &&
        r.degeneracy.valid && r.degeneracy.num_degenerate <= cfg_.witness.resolve_max_degenerate &&
        static_cast<double>(r.num_inliers) / r.num_points >= cfg_.witness.resolve_min_inliers &&
        (residuals_.size() == 0 || residuals_.median() <= 0.0 ||
        r.residual_rms <= cfg_.integrity.residual_ratio_max * residuals_.median());
      if (ok && r.degeneracy.num_degenerate == 0) {
        const SE3 d_r = T_prev_.inverse() * r.T;
        if (best_trans) {
          ok = (d_r.translation() - d_best.translation()).norm() <= cfg_.cov.graph_check_min;
        }
        if (ok && best_rot) {ok = angleOf(d_r.so3().inverse() * d_best.so3()) <= rot_min;}
      } else if (ok) {
        // agreement only where LiDAR can see: along an unobservable axis r.T holds T's value
        const Vec6 xi = removeDegenerate(logRT(T_w.inverse() * r.T), r.degeneracy);
        if (best_trans) {ok = xi.tail<3>().norm() <= cfg_.cov.graph_check_min;}
        if (ok && best_rot) {ok = xi.head<3>().norm() <= rot_min;}
      }
      res_.resolve = ok ? 1 : -1;
      if (ok) {
        resolved = true;
        T = r.T;
        const double dof_r = std::max(1, r.num_inliers - 6);
        if (tm) {terms_.clear();}
        cov_lidar = registrationCovariance(r.H, r.degeneracy, r.sum_weighted_maha / dof_r, cfg_,
          tm ? &terms_ : nullptr) * cfg_.witness.resolve_sigma_scale;
        if (tm) {terms_.multiply(sigma_term::M_RESOLVE);}
        if (v.flags & (flags::DESKEW_FALLBACK | flags::SENSOR_BLOCKED | flags::IMU_MISSING |
          flags::GYRO_GATE_DISABLED))
        {
          cov_lidar *= cfg_.cov.fallback_scale;
          if (tm) {terms_.multiply(sigma_term::M_FALLBACK);}
        }
        if (v.flags & flags::LIDAR_ONLY) {
          cov_lidar *= cfg_.lidar_only.sigma_scale;
          const double s = cfg_.lidar_only.rot_sigma;
          cov_lidar.topLeftCorner<3, 3>() += s * s * Mat3::Identity();
          if (tm) {
            terms_.multiply(sigma_term::M_LIDAR_ONLY);
            terms_.addRot(sigma_term::LO_ROT, 1.0);
          }
        }
      }
      res_.timings.extra_solves += msSince(tr);
    }
    if (!resolved) {
      if (cover_t > 0.0) {
        const double st = cfg_.cov.graph_check_scale * cover_t;
        cov_lidar.bottomRightCorner<3, 3>() += st * st * Mat3::Identity();
        if (tm) {terms_.addTrans(sigma_term::COVER_T, cover_t * cover_t);}
      }
      if (cover_r > 0.0) {
        const double sr = cfg_.cov.graph_check_scale * cover_r;
        cov_lidar.topLeftCorner<3, 3>() += sr * sr * Mat3::Identity();
        if (tm) {terms_.addRot(sigma_term::COVER_R, cover_r * cover_r);}
      }
    }
    graph_inflated = cover_t > 0.0 || cover_r > 0.0;
  }
  // Corridor exit (DECISIONS I66): a solve just after a degenerate stretch may move far from
  // the seed along the formerly degenerate direction, against map content inserted at drifted
  // poses. Cover that correction. Only ever inflates; LiDAR's own seed and solve (rule 1).
  if (recent_deg_n_ > 0 && a.degeneracy.num_degenerate == 0 &&
    cfg_.cov.post_degenerate_scale > 0.0 &&
    t_ref - recent_deg_t_ <= fromSec(cfg_.cov.post_degenerate_time))
  {
    // Two references: the seed, and the motion frozen at the last degenerate scan. The second
    // also covers the scans after the snap, whose twist seed already repeats the snapped step.
    const Vec6 corr = logRT(seed.T_seed.inverse() * T);
    Vec6 dev = Vec6::Zero();
    if (has_prev_) {
      dev = logRT(T_prev_.inverse() * T) - recent_deg_twist_ * toSec(t_ref - t_prev_);
    }
    for (int k = 0; k < recent_deg_n_; ++k) {
      const Vec6 & u = recent_deg_dirs_[static_cast<std::size_t>(k)];
      const double c = cfg_.cov.post_degenerate_scale *
        std::max(std::abs(u.dot(corr)), std::abs(u.dot(dev)));
      cov_lidar += c * c * u * u.transpose();
      if (tm) {
        const double c1 = std::max(std::abs(u.dot(corr)), std::abs(u.dot(dev)));
        terms_.add(sigma_term::POSTDEG, 0, c1 * c1 * u * u.transpose());
      }
      if (k == 0) {res_.post_degenerate_sigma = c;}
    }
  }
  if (a.degeneracy.num_degenerate > 0) {
    recent_deg_n_ = degenerateDirections(a.degeneracy, recent_deg_dirs_);
    recent_deg_t_ = t_ref;
    const double dt = has_prev_ ? toSec(t_ref - t_prev_) : 0.0;
    recent_deg_twist_ = dt > 1e-3 ? Vec6(logRT(T_prev_.inverse() * T) / dt) : Vec6::Zero();
  }
  if (old_used) {
    const double st = guard_failed ? cfg_.map.guard_fail_trans : cfg_.map.guard_scale * guard_t;
    const double sr = guard_failed ? cfg_.map.guard_fail_rot_deg * kDegToRad :
      cfg_.map.guard_scale * guard_r;
    cov_lidar.bottomRightCorner<3, 3>() += st * st * Mat3::Identity();
    cov_lidar.topLeftCorner<3, 3>() += sr * sr * Mat3::Identity();
    if (tm && guard_failed) {
      terms_.addTrans(sigma_term::GUARD_FAIL_T, 1.0);
      terms_.addRot(sigma_term::GUARD_FAIL_R, 1.0);
    } else if (tm) {
      terms_.addTrans(sigma_term::GUARD_T, guard_t * guard_t);
      terms_.addRot(sigma_term::GUARD_R, guard_r * guard_r);
    }
  }

  // Long map (I53, opt-in): may move T by a checked, rate-limited correction. Only a clean
  // ACCEPT is eligible; every failed check leaves T_r and Σ_r (the emitter covers corrections).
  bool long_clean = false;
  if (long_map_.enabled()) {
    t0 = WallClock::now();
    const bool eligible = v.verdict == Verdict::ACCEPT && !recovering && !graph_inflated &&
      !(v.flags & (flags::DESKEW_FALLBACK | flags::SENSOR_BLOCKED | flags::IMU_MISSING |
      flags::GYRO_GATE_DISABLED)) && !((v.flags & flags::SEED_NO_GRAPH) && !graph_.empty());
    if (eligible) {T = longMapStep(T, cov_lidar, a, t_ref, tau, median_range, long_clean);}
    res_.timings.long_map = msSince(t0);
  }

  // S8
  t0 = WallClock::now();
  // A constant-velocity deskew (IMU gap / lost) may leave rotational smear: such a scan may
  // emit an inflated factor but must not shape the map that later scans are measured against.
  // a re-solved scan contains a moving object: it must not shape the map (I57)
  if (!resolved && !(v.flags & (flags::DESKEW_FALLBACK | flags::IMU_MISSING))) {
    maybeInsert(T, t_ref, v.verdict, a.degeneracy.num_degenerate);
  }
  if (long_clean) {longMapInsert(T, t_ref);}
  res_.timings.map = msSince(t0);

  // S9: this scan becomes a potential graph frame. Request answers (also for requests that
  // arrive later) happen in answerRequests(); overlap mode decides here.
  t0 = WallClock::now();
  FrameRecord & rec = recordFrame(t_ref, T, cov_lidar);
  FactorOut & f = rec.attrs;
  f.health = a.degeneracy.num_degenerate > 0 ? health::DEGRADED : health::OK;
  f.hessian_eigenvalues = a.degeneracy.eigenvalues;
  f.num_degenerate = degenerateDirections(a.degeneracy, f.degenerate_directions);   // LiDAR frame
  f.inlier_ratio = static_cast<float>(res_.inlier_ratio);
  f.residual_rms = static_cast<float>(a.residual_rms);
  f.flags = v.flags | (old_used ? flags::OLD_MAP_USED : 0u) |
    (resolved ? flags::MOVING_OBJECT_REMOVED : 0u);
  res_.flags = f.flags;
  if (!emitter_.requestMode() &&
    (!emitter_.hasAnchor() || emitter_.overlap(cloud_, T) < cfg_.emit.overlap_new_kf))
  {
    emitter_.emitNewest(rec, cloud_, res_.voxel_size, res_.factors);
  }
  res_.timings.emit = msSince(t0);

  // bookkeeping
  updateMotionModels(T, t_ref, seed, a.degeneracy);
  residuals_.push(a.residual_rms);
  updateBias(T, t_ref, imu_usable);
  if (long_map_.enabled()) {
    if (has_prev_) {
      path_len_ += (T_prev_.inverse() * T).translation().norm();
      T_pp_ = T_prev_;
      t_pp_ = t_prev_;
      has_pp_ = true;
    }
  }
  T_prev_ = T;
  t_prev_ = t_ref;
  has_prev_ = true;

  res_.verdict = v.verdict;
  res_.pose_valid = true;
  res_.T_odom_lidar = T_align_ * T;
  res_.T_odom_base = res_.T_odom_lidar * T_lidar_base_;
  const SO3 R_bl = ext_.T_base_lidar.so3();
  res_.w_base = R_bl * lo_vel_.w_lidar;
  res_.v_base = R_bl * lo_vel_.v_lidar - res_.w_base.cross(ext_.T_base_lidar.translation());
  if (v.verdict == Verdict::ACCEPT) {++diag_.accepted;} else {++diag_.degraded;}
  sm_.onVerdict(v.verdict, t_ref);
}

void Pipeline::updateMotionModels(const SE3 & T, TimeNs t_ref, const SeedResult & seed,
  const DegeneracyInfo & deg)
{
  if (!has_prev_) {return;}
  const SE3 d = T_prev_.inverse() * T;
  gate_.update(seed.T_seed.inverse() * T, d.translation().norm());
  // LO velocity over a baseline of >= kVelBaseline: consecutive reference times can be ms apart
  // (a scan referenced at its end, the next at a request time), and 1 cm of pose noise over
  // 7 ms is > 1 m/s (it seeded a 0.3 m error and a LOST on rough 5, measured).
  if (!has_vel_anchor_) {
    vel_anchor_t_ = t_prev_;
    vel_anchor_T_ = T_prev_;
    has_vel_anchor_ = true;
  }
  // graph-gate window (>= kGateBaseline)
  if (!has_gate_anchor_) {
    gate_anchor_t_ = t_prev_;
    gate_anchor_T_ = T_prev_;
    has_gate_anchor_ = true;
    gate_unobs_.setZero();
  }
  if (cfg_.seed.graph_gate_observable && deg.num_degenerate > 0) {
    // degenerate directions with a translation share, in the window's anchor LiDAR frame
    std::array<Vec6, 3> dirs;
    const int n = degenerateDirections(deg, dirs);
    const Mat3 R_ak = (gate_anchor_T_.so3().inverse() * T.so3()).matrix();
    for (int i = 0; i < n; ++i) {
      const Vec3 dt = dirs[static_cast<std::size_t>(i)].tail<3>();
      if (dt.norm() > 0.5) {
        const Vec3 u = R_ak * dt.normalized();
        gate_unobs_ += u * u.transpose();
      }
    }
  }
  const double gdt = toSec(t_ref - gate_anchor_t_);
  if (gdt >= kGateBaseline) {
    lo_vel_.gate_valid = gdt < 2.0;
    lo_vel_.g0 = gate_anchor_t_;
    lo_vel_.g1 = t_ref;
    lo_vel_.g_disp = (gate_anchor_T_.inverse() * T).translation();
    lo_vel_.g_proj.setIdentity();
    if (cfg_.seed.graph_gate_observable && gate_unobs_.trace() > 0.0) {
      // drop every direction that was degenerate in any scan of the window
      const Eigen::SelfAdjointEigenSolver<Mat3> es(gate_unobs_);
      for (int k = 0; k < 3; ++k) {
        if (es.eigenvalues()(k) > 0.5) {
          const Vec3 e = es.eigenvectors().col(k);
          lo_vel_.g_proj -= e * e.transpose();
        }
      }
    }
    gate_anchor_t_ = t_ref;
    gate_anchor_T_ = T;
    gate_unobs_.setZero();
  }
  const double dt = toSec(t_ref - vel_anchor_t_);
  if (dt < kVelBaseline) {return;}
  if (dt < 1.0) {
    const SE3 dv = vel_anchor_T_.inverse() * T;
    lo_vel_.v_lidar = dv.translation() / dt;
    lo_vel_.w_lidar = dv.so3().log() / dt;
    lo_vel_.valid = true;
    lo_vel_.t0 = vel_anchor_t_;
    lo_vel_.t1 = t_ref;
  } else {
    lo_vel_.valid = false;
  }
  vel_anchor_t_ = t_ref;
  vel_anchor_T_ = T;
}

void Pipeline::updateBias(const SE3 & T, TimeNs t_ref, bool imu_usable)
{
  if (!cfg_.imu.enabled || !imu_usable || !has_prev_) {
    bias_.closeWindow();
    return;
  }
  const SE3 d = T_prev_.inverse() * T;
  const double g = cfg_.standstill.gross_factor;
  const bool lo_still = d.translation().norm() < g * cfg_.standstill.lo_motion_max &&
    angleOf(d) < g * cfg_.standstill.lo_rot_max_deg * kDegToRad;
  const bool still = lo_still && jointsStillAt(joints_, cfg_, t_ref) &&
    gyroStillAt(imu_, cfg_, bias_.bias(), t_ref);
  bias_.update(still, t_prev_, t_ref, &imu_, T);
}

void Pipeline::maybeInsert(const SE3 & T, TimeNs t_ref, Verdict v, int num_degenerate)
{
  if (v == Verdict::DEGRADED && num_degenerate > 1) {return;}   // map would be mostly seed
  if (has_insert_) {
    const SE3 d = T_last_insert_.inverse() * T;
    if (d.translation().norm() < cfg_.map.insert_dist &&
      angleOf(d) < cfg_.map.insert_rot_deg * kDegToRad)
    {
      // persistent map (I56): every clean scan counts towards confirming the voxels it sees
      map_.observe(cloud_, T, t_ref);
      return;
    }
  }
  if (t_ref - last_stale_check_ >= kNsPerSec) {
    map_.removeStale(t_ref, T.translation());
    last_stale_check_ = t_ref;
  }
  if (map_.needsRebin(res_.voxel_size)) {map_.rebin(res_.voxel_size);}
  diag_.map_carved += map_.carve(cloud_, T);
  diag_.map_points_dropped += map_.insert(cloud_, T, t_ref);
  map_.observe(cloud_, T, t_ref);   // after the insert: the creating scan counts too
  T_last_insert_ = T;
  has_insert_ = true;
  res_.map_updated = true;
}

SE3 Pipeline::longMapStep(const SE3 & T_r, const Mat6 & cov_r, const AlignResult & a,
  TimeNs t_ref, double tau, double L, bool & clean)
{
  clean = false;
  long_map_.tickBlacklists();
  const double step = has_prev_ ? (T_prev_.inverse() * T_r).translation().norm() : 0.0;
  long_map_.prepareQuery(path_len_ + step);
  const bool carve_recent = t_ref - last_carve_t_ <= kNsPerSec;
  res_.long_conflict_ratio = carve_recent && last_carve_.rays > 0 ?
    static_cast<double>(last_carve_.conflict_rays) / last_carve_.rays : 0.0;
  res_.long_dynamic_ratio = carve_recent && last_carve_.rays > 0 ?
    static_cast<double>(last_carve_.misses) / last_carve_.rays : 0.0;
  LongStatus st;
  SE3 T = T_r;
  if (long_gate_.inCooldown(t_ref)) {
    res_.long_status = static_cast<std::uint8_t>(LongStatus::COOLDOWN);
    return T;   // not clean: nothing is rebuilt until the cooldown ends
  }
  if (long_map_.promotedCount() == 0) {
    st = LongStatus::EMPTY;
  } else if (carve_recent && long_gate_.suspended(last_carve_)) {
    res_.long_status = static_cast<std::uint8_t>(LongStatus::SUSPENDED);
    return T;   // dynamic scene: neither use nor feed the long map
  } else {
    const LongAlignResult l = reg_.alignLong(map_, long_map_, cloud_, T_r, tau, L,
      T_r.translation());
    res_.long_overlap = l.long_overlap;
    res_.long_inliers = l.long_inliers;
    if (!l.attempted) {
      st = LongStatus::NO_OVERLAP;
    } else {
      SE3 T_pred;
      bool has_pred = false;
      if (has_prev_ && has_pp_ && t_prev_ > t_pp_) {
        const double r = toSec(t_ref - t_prev_) / toSec(t_prev_ - t_pp_);
        if (r > 0.0 && r <= 3.0) {
          T_pred = T_prev_ * expRT(r * logRT(T_pp_.inverse() * T_prev_));
          has_pred = true;
        }
      }
      const LongDecision d = long_gate_.decide(l, reg_, long_map_, T_r, cov_r, a.degeneracy, tau,
        has_pred, T_pred);
      st = d.status;
      res_.long_chi2 = d.chi2;
      res_.long_delta_raw = d.delta_raw;
      res_.long_delta_applied = d.delta_applied;
      res_.long_failed_submap = d.failed_submap;
      if (st == LongStatus::USED) {
        T = T_r * expRT(d.delta_applied);
        corr_rot_cum_ += d.delta_applied.head<3>().norm();
        corr_trans_cum_ += d.delta_applied.tail<3>().norm();
      }
      long_gate_.evaluateProbation(reg_, long_map_, T, tau);
      if (long_gate_.watchdog(d, T_r.so3())) {
        flushLongMap(true, t_ref);
        res_.long_flushed = true;
        res_.long_status = static_cast<std::uint8_t>(st);
        return T_r;   // never keep a correction from a map that is being flushed
      }
    }
  }
  res_.long_status = static_cast<std::uint8_t>(st);
  clean = st == LongStatus::EMPTY || st == LongStatus::NO_OVERLAP || st == LongStatus::USED;
  return T;
}

void Pipeline::longMapInsert(const SE3 & T, TimeNs t_ref)
{
  long_map_.updateSubmap(t_ref, T, path_len_ + (has_prev_ ?
    (T_prev_.inverse() * T).translation().norm() : 0.0));
  last_carve_ = long_map_.carve(cloud_, T);
  last_carve_t_ = t_ref;
  long_map_.insert(cloud_, T, t_ref);
  if (t_ref - last_long_maintain_ >= kNsPerSec) {
    long_map_.maintain(t_ref);
    last_long_maintain_ = t_ref;
  }
  res_.long_inserted = true;
  ++diag_.long_inserted;
}

void Pipeline::flushLongMap(bool watchdog, TimeNs t)
{
  long_map_.flush();
  if (watchdog) {
    long_gate_.noteFlush(t);
    ++diag_.long_flushes;
  } else {
    long_gate_.reset();
    ++diag_.long_resets;
  }
  last_carve_ = CarveStats{};
}

void Pipeline::updatePercentiles()
{
  diag_.timing_median_ms = timings_.median();
  diag_.timing_p99_ms = timings_.percentile(0.99);
  diag_.timing_max_ms = timings_.max();
}

void Pipeline::fillDiagnostics()
{
  diag_.state = sm_.state();
  diag_.chain_id = chain_id_;
  diag_.factors = emitter_.factors();
  diag_.anchors = emitter_.anchors();
  diag_.requests_received = emitter_.requestsReceived();
  diag_.requests_answered = emitter_.requestsAnswered();
  diag_.requests_missed = emitter_.requestsMissed();
  diag_.losts = sm_.losts();
  diag_.recoveries = sm_.recoveries();
  diag_.chain_breaks = sm_.chainBreaks();
  diag_.map_rebins = map_.rebins();
  diag_.clock_faults = clock_.faults();
  diag_.clock_skew = clock_.skew();
  diag_.lidar_latency = clock_.lidarLatency();
  diag_.imu_latency = clock_.imuLatency();
  diag_.ptp_offset = clock_.ptpOffset();
  diag_.imu_rate = imu_.rate();
  diag_.map_fine = map_.fine().size();
  diag_.map_coarse = map_.coarse().size();
  if (map_.persistent() && res_.t_ref - last_old_count_ >= 10 * kNsPerSec) {
    diag_.map_old = map_.countOld(res_.t_ref);   // O(map): every 10 s only
    last_old_count_ = res_.t_ref;
  }
  diag_.voxel = res_.voxel_size;
  diag_.gate = gate_.tau();
  diag_.gyro_bias = bias_.bias();
  diag_.bias_calibrated = bias_.calibrated();
  diag_.last_timings = res_.timings;
  diag_.last_flags = res_.flags;
  diag_.last_num_degenerate = res_.num_degenerate;
  if (!res_.factors.empty()) {diag_.last_eigenvalues = res_.factors.back().hessian_eigenvalues;}
  if (long_map_.enabled()) {
    ++diag_.long_status[res_.long_status];
    diag_.long_voxels = long_map_.size();
    diag_.long_promoted = long_map_.promotedCount();
  }
}

FrameRecord & Pipeline::recordFrame(TimeNs t_ref, const SE3 & T, const Mat6 & cov_lidar)
{
  FrameRecord & rec = emitter_.newRecord();
  rec.T_odom_lidar = T;
  rec.cov_lidar = cov_lidar;
  // debug terms: the tracking path filled terms_; INIT / anchor frames carry their fixed variance
  if (sigma_terms_on_) {
    if (terms_.n == 0) {terms_.add(sigma_term::FIXED, 0, cov_lidar);}
    rec.terms = terms_;
    terms_.clear();
  }
  rec.corr_rot = corr_rot_cum_;
  rec.corr_trans = corr_trans_cum_;
  rec.setMotion(res_.t_start, res_.t_end, t_ref, fromSec(cfg_.emit.request_tolerance), v_deskew_,
    deskew_.lever(), [this](double dt) {return deskew_.rotationAt(dt);});
  return rec;
}

const FactorList & Pipeline::answerRequests()
{
  late_.clear();
  if (emitter_.answerRequests(late_) > 0) {
    diag_.last_eigenvalues = late_.back().hessian_eigenvalues;
  }
  diag_.factors = emitter_.factors();
  diag_.anchors = emitter_.anchors();
  diag_.requests_received = emitter_.requestsReceived();
  diag_.requests_answered = emitter_.requestsAnswered();
  diag_.requests_missed = emitter_.requestsMissed();
  return late_;
}

}  // namespace stride
