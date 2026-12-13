// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride::Pipeline: the whole STRIDE LiDAR odometry for one sensor (docs/DESIGN.md "Pipeline
// stages"). Single-threaded API (the caller serialises inputs; OpenMP is used inside process).
// All memory is allocated in the constructor; process() does not allocate (tested).
//
// Typical use (stride_ros worker thread, stride_tools replay):
//   pipeline.addImu(...), addJoints(...), addGraphOdom(...), addNodeRequest(...)  as they arrive
//   if (pipeline.coverage(scan_end) == Coverage::READY || next scan already arrived)
//     const ScanResult& r = pipeline.process(scan, arrival);
#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <memory>

#include "stride_core/config/config.hpp"
#include "stride_core/deskew/bias_estimator.hpp"
#include "stride_core/deskew/deskew.hpp"
#include "stride_core/deskew/imu_buffer.hpp"
#include "stride_core/emit/emitter.hpp"
#include "stride_core/integrity/long_map_gate.hpp"
#include "stride_core/map/local_map.hpp"
#include "stride_core/map/long_map.hpp"
#include "stride_core/preprocess/downsample.hpp"
#include "stride_core/preprocess/self_filter.hpp"
#include "stride_core/preprocess/validation.hpp"
#include "stride_core/registration/point_covariance.hpp"
#include "stride_core/registration/registration.hpp"
#include "stride_core/registration/seed.hpp"
#include "stride_core/state/state_machine.hpp"
#include "stride_core/types/outputs.hpp"
#include "stride_core/util/rolling.hpp"

namespace stride {

/// Counters and latest values for /diagnostics (copied out by the caller).
struct Diagnostics
{
  HealthState state{HealthState::INIT};
  std::uint64_t chain_id{0};
  std::uint64_t scans{0}, accepted{0}, degraded{0}, rejected{0}, skipped{0};
  std::array<std::uint64_t, static_cast<std::size_t>(RejectReason::COUNT)> reject_reasons{};
  std::uint64_t factors{0}, anchors{0};
  std::uint64_t requests_received{0}, requests_answered{0}, requests_missed{0};
  std::uint64_t losts{0}, recoveries{0}, chain_breaks{0}, map_rebins{0};
  std::uint64_t dropped_scans{0};          ///< scans missing in the input stream
  std::uint64_t imu_rejected{0}, joints_rejected{0}, graph_rejected{0};
  std::uint64_t graph_gated{0};            ///< scans whose seed ignored the graph (gate / hold-off)
  std::uint64_t deskew_fallbacks{0}, blocked_scans{0}, joints_missing_scans{0};
  std::uint64_t map_points_dropped{0};
  std::uint64_t clock_faults{0};
  double clock_skew{0}, lidar_latency{0}, imu_latency{0}, ptp_offset{0};
  double imu_rate{0};
  std::size_t map_fine{0}, map_coarse{0};
  std::size_t map_old{0};                  ///< persistent map: voxels past the time-to-live
  std::uint64_t map_carved{0};             ///< persistent map: free-space misses counted
  double voxel{0}, gate{0};
  Vec3 gyro_bias{Vec3::Zero()};
  bool bias_calibrated{false};
  bool moving_init{false};       ///< the cold INIT finished from motion (I76)
  std::uint64_t reinit_kept{0};  ///< re-INITs placed against the kept map (I77)
  std::uint64_t reinit_place_attempts{0};   ///< kept-map placement solves (I77)
  double reinit_place_inlier_ratio{-1.0};   ///< last placement solve: inlier share (-1: none)
  double reinit_place_inlier_needed{-1.0};  ///< keep_map_inlier_scale * integrity.inlier_min
  double reinit_place_residual_ratio{-1.0}; ///< last placement: residual rms / tracking median (0: no median)
  bool reinit_place_converged{false};       ///< last placement solve converged without blow-up
  double timing_median_ms{0}, timing_p99_ms{0}, timing_max_ms{0};
  StageTimings last_timings;
  std::uint32_t last_flags{0};
  int last_num_degenerate{0};
  Vec6 last_eigenvalues{Vec6::Zero()};
  // long map (I53)
  std::array<std::uint64_t, static_cast<std::size_t>(LongStatus::COUNT)> long_status{};
  std::uint64_t long_flushes{0};           ///< watchdog flushes
  std::uint64_t long_resets{0};            ///< flushes on chain start / LOST
  std::uint64_t long_inserted{0};          ///< clean scans added
  std::size_t long_voxels{0}, long_promoted{0};
  double availability() const
  {
    return requests_received ? static_cast<double>(requests_answered) /
           static_cast<double>(requests_received) : 1.0;
  }
};

class Pipeline
{
public:
  enum class Coverage { READY, WAIT };

  Pipeline(const Config & cfg, const Extrinsics & ext,
    std::shared_ptr<const KinematicModel> kinematics = nullptr);

  // ---- inputs (message time) -------------------------------------------------------------
  void addImu(const ImuSample & s, TimeNs arrival);
  void addJoints(const JointSample & s);
  void addGraphOdom(const GraphOdomSample & s);
  /// Feedback source `source` (0 .. witness.count-1): pose + twist of the base, like graph
  /// odometry. Only compared with LO's step (Σ inflation); never used in the registration.
  void addWitness(int source, const GraphOdomSample & s);
  /// Offline experiments only: a separate pose source for deskew.translation odom_pose (e.g. a
  /// higher-rate reference). When it has samples it replaces graph odometry in the deskew
  /// profile (never in the seed or the checks), without the graph-seed condition.
  void addDeskewOdom(const GraphOdomSample & s);
  void addNodeRequest(TimeNs t);
  void addPtpOffset(TimeNs t, double offset_s);

  /// READY when the IMU covers the scan end (or the IMU is unused/lost); WAIT otherwise. The
  /// caller processes anyway once the next scan has arrived (then the gap is handled as an
  /// IMU gap), so a stalled IMU never stalls the LiDAR.
  Coverage coverage(TimeNs scan_end) const;

  /// Run S0..S9 on one scan. `arrival`: receive time of the scan message.
  const ScanResult & process(const RawScan & scan, TimeNs arrival);

  /// Answer node requests that arrived after the scan containing them was processed (call
  /// after addNodeRequest(); process() does the same). Valid until the next call.
  const FactorList & answerRequests();

  // ---- outputs / state -------------------------------------------------------------------
  HealthState state() const {return sm_.state();}
  std::uint64_t chainId() const {return chain_id_;}
  const Diagnostics & diagnostics() const {return diag_;}
  /// Refresh timing percentiles (call at the diagnostics rate, not per scan).
  void updatePercentiles();
  const Cloud & deskewedCloud() const {return cloud_;}
  const LocalMap & localMap() const {return map_;}
  const LongMap & longMap() const {return long_map_;}
  /// Test hook (fault injection): mutable long map.
  LongMap & longMapForTest() {return long_map_;}
  std::size_t exportMap(std::vector<Vec3> & out, std::size_t max_points) const
  {
    return map_.exportFine(out, max_points);
  }
  const Config & config() const {return cfg_;}
  /// Output odom frame <- internal LO frame (gravity alignment fixed when INIT completes).
  /// exportMap() returns internal-frame points; apply this for display next to the odometry.
  const SE3 & outputAlignment() const {return T_align_;}
  const Extrinsics & extrinsics() const {return ext_;}
  bool justLost() const {return just_lost_;}

  /// Debug (calibration tooling): record every emitted factor's covariance terms
  /// (types/sigma_terms.hpp). Never changes a decision or an output. Off by default.
  void setSigmaTerms(bool on) {sigma_terms_on_ = on; emitter_.setSigmaTerms(on);}
  /// Records of the factors emitted since the last clearSigmaTermsLog().
  const SigmaTermsLog & sigmaTermsLog() const {return emitter_.sigmaTermsLog();}
  void clearSigmaTermsLog() {emitter_.clearSigmaTermsLog();}

private:
  struct Verdicts
  {
    Verdict verdict{Verdict::ACCEPT};
    RejectReason reason{RejectReason::NONE};
    std::uint32_t flags{0};
  };

  void reject(RejectReason reason, bool registered);
  void handleInit(TimeNs t_ref, const SeedResult & seed, double median_range, bool imu_usable);
  void handleTracking(TimeNs t_ref, const SeedResult & seed, double median_range,
    bool imu_usable, bool recovering, std::uint32_t scan_flags);
  /// FrameRecord of the scan being processed (pose at t_ref, covariance, deskew motion).
  FrameRecord & recordFrame(TimeNs t_ref, const SE3 & T, const Mat6 & cov_lidar);
  Verdicts evaluate(const AlignResult & a, const SeedResult & seed, TimeNs t_ref,
    bool imu_usable, bool recovering, std::uint32_t scan_flags);
  void finishInit(TimeNs t_ref, const SE3 & T_current);
  void startChain(TimeNs t_ref);
  void updateMotionModels(const SE3 & T, TimeNs t_ref, const SeedResult & seed,
    const DegeneracyInfo & deg);
  void updateBias(const SE3 & T, TimeNs t_ref, bool imu_usable);
  void maybeInsert(const SE3 & T, TimeNs t_ref, Verdict v, int num_degenerate);
  double effectiveGate() const;
  /// Long map (I53): two-tier registration + gate; returns the pose to use (T_r if anything
  /// fails). `clean` = the scan may feed the long map.
  SE3 longMapStep(const SE3 & T_r, const Mat6 & cov_r, const AlignResult & a, TimeNs t_ref,
    double tau, double L, bool & clean);
  void longMapInsert(const SE3 & T, TimeNs t_ref);
  void flushLongMap(bool watchdog, TimeNs t);
  void fillDiagnostics();

  Config cfg_;
  Extrinsics ext_;
  SE3 T_lidar_base_;

  // modules
  ScanValidator validator_;
  ClockHealth clock_;
  ImuBuffer imu_;
  TimeRing<JointSample> joints_;
  GraphOdomBuffer graph_;
  std::vector<GraphOdomBuffer> witnesses_;
  GraphOdomBuffer deskew_odom_;
  bool deskew_odom_pose_{false};
  SelfFilter self_;
  Preprocessor pre_;
  Cloud cloud_;
  Deskewer deskew_;
  PointCovariance cov_;
  SeedModel seed_model_;
  LocalMap map_;
  Registration reg_;
  AdaptiveGate gate_;
  BiasEstimator bias_;
  MotionBias motion_bias_;        ///< cold INIT while moving (DECISIONS I76)
  StateMachine sm_;
  Emitter emitter_;
  LongMap long_map_;
  LongMapGate long_gate_;
  TimeNs scan_offset_;           ///< scan.time_offset
  TimeNs imu_offset_;            ///< imu.time_offset
  RollingWindow residuals_;
  RollingWindow timings_;

  // pose / chain state
  bool has_prev_{false};
  TimeNs t_prev_{0};
  // directions (LiDAR frame, unit [rot, trans]) of the last scan with a degenerate solve
  std::array<Vec6, 3> recent_deg_dirs_{Vec6::Zero(), Vec6::Zero(), Vec6::Zero()};
  int recent_deg_n_{0};
  TimeNs recent_deg_t_{0};
  Vec6 recent_deg_twist_{Vec6::Zero()};   ///< LiDAR-frame twist at that scan [rad/s, m/s]
  SE3 T_prev_;                   ///< odom <- lidar at t_prev_ (last accepted scan)
  SE3 T_last_insert_;
  bool has_insert_{false};
  LoVelocity lo_vel_;
  static constexpr double kVelBaseline = 0.05;   ///< min LO velocity baseline [s]
  bool has_vel_anchor_{false};
  TimeNs vel_anchor_t_{0};
  SE3 vel_anchor_T_;
  static constexpr double kGateBaseline = 0.4;   ///< graph-gate comparison window [s]
  bool has_gate_anchor_{false};
  TimeNs gate_anchor_t_{0};
  SE3 gate_anchor_T_;
  Mat3 gate_unobs_{Mat3::Zero()};  ///< sum of n n^T, degenerate translation directions in the window
  bool init_map_built_{false};
  TimeNs init_start_{0};         ///< first scan of the cold INIT, or its last still stretch (I78)
  TimeNs init_still_from_{0};    ///< start of the current still stretch in INIT
  bool init_still_run_{false};   ///< INIT is in a still stretch
  bool last_reinit_kept_{false};  ///< the last re-INIT kept the map (I77)
  std::uint64_t tracked_at_reinit_{0};   ///< accepted + degraded scans at that re-INIT
  bool warm_init_{false};        ///< next INIT is a warm restart (DECISIONS D3)
  SE3 T_init_first_;             ///< pose the cold-INIT map was built at
  SE3 T_align_;                  ///< output odom <- internal LO frame (gravity alignment at INIT)
  std::uint64_t chain_id_{0};
  TimeNs last_stale_check_{0};
  TimeNs last_old_count_{0};
  TimeNs last_reject_t_{std::numeric_limits<TimeNs>::min()};   ///< for integrity.gyro_gap_scale
  bool just_lost_{false};
  bool gyro_available_for_check_{false};
  // long map state
  double path_len_{0.0};         ///< path length of the internal LO trajectory [m]
  bool has_pp_{false};           ///< pose before T_prev_ (constant-velocity prediction)
  TimeNs t_pp_{0};
  SE3 T_pp_;
  double corr_rot_cum_{0.0}, corr_trans_cum_{0.0};
  CarveStats last_carve_;
  TimeNs last_carve_t_{0};
  TimeNs last_long_maintain_{0};

  static constexpr double kAnchorVariance = 1e-4;   ///< INIT frame (anchor only, never a factor end)
  Vec3 v_deskew_{Vec3::Zero()};  ///< velocity the current scan was deskewed with
  ScanResult res_;
  FactorList late_;
  bool sigma_terms_on_{false};
  SigmaTerms terms_;              ///< debug: terms of the scan being processed
  Diagnostics diag_;
};

}  // namespace stride
