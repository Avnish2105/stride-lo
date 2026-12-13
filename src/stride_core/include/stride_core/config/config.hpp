// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// All STRIDE parameters with their defaults (docs/DESIGN.md "Default parameters" + the choices
// in docs/DECISIONS.md). The single schema (names, ranges, descriptions) is visitParams() in
// schema.hpp: stride_ros declares ROS parameters from it, stride_tools loads YAML through it, and
// validate() / configHash() walk it. Angles in this struct are in DEGREES where the name says
// so (`*_deg`), everything else SI.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "stride_core/types/inputs.hpp"

namespace stride {

struct Config
{
  struct Limits
  {
    int max_raw_points = 40000;            ///< points per scan accepted (rest dropped + counted)
    int max_registration_points = 20000;   ///< after downsampling (uniform thinning beyond)
    int map_fine_capacity = 1500000;       ///< voxels (sized for the 1 km map, I60; was 600k)
    int map_coarse_capacity = 300000;      ///< voxels (was 80k)
    int imu_buffer = 2048;                 ///< samples (>= 2 s at 500 Hz + margin)
    int joint_buffer = 4096;               ///< samples
    int graph_buffer = 512;                ///< graph odometry samples
    int request_buffer = 64;               ///< pending node requests
    int frame_records = 8;                 ///< accepted scans kept to answer late requests
    int timing_window = 600;               ///< scans kept for timing percentiles
    int long_map_capacity = 400000;        ///< long-map voxels (allocated only if enabled)
    int long_map_submaps = 64;             ///< long-map submap records (ring)
    int long_map_reg_points = 4000;        ///< points used by the long-map registration
    int witness_buffer = 512;              ///< samples per witness source
  } limits;

  /// Optional feedback sources ("witnesses", DECISIONS I55): other estimates of the body motion
  /// (leg odometry, camera SLAM / VIO, wheel odometry, ...), each a pose + twist stream like graph
  /// odometry. They never enter the registration cost; a witness that disagrees with LO's step
  /// over a scan beyond cov.graph_check_min / graph_check_rot_min_deg widens that scan's Σ.
  struct Witness
  {
    int count = 0;                                   ///< sources in use (0..4)
    std::vector<double> use_rot{1.0, 1.0, 1.0, 1.0};   ///< per source: compare rotation (0/1)
    std::vector<double> use_trans{1.0, 1.0, 1.0, 1.0}; ///< per source: compare translation (0/1)
    double timeout = 0.5;                            ///< samples older than this are not used [s]
    /// Moving-object re-solve (DECISIONS I57, on by default since I60): when a witness disagrees above the
    /// floors, solve again from the witness pose with a tight gate (only points that fit the
    /// map there: the static world). Accepted only if LiDAR alone converges there with enough
    /// support and agrees with the witness; the factor is that LiDAR-only solve, Σ x scale,
    /// flag MOVING_OBJECT_REMOVED, the scan is not inserted. Otherwise Σ is inflated as before.
    bool resolve = true;
    double resolve_gate = 0.15;                      ///< correspondence gate of the re-solve [m]
    double resolve_min_inliers = 0.3;                ///< share of points that must support it
    double resolve_sigma_scale = 4.0;                ///< Σ multiplier of an accepted re-solve
    int resolve_max_degenerate = 1;                  ///< unobservable directions allowed
    /// Graph odometry (topics.graph_odom) is independent of STRIDE's factors (DECISIONS I75).
    /// false (default): it is the backend that consumes the factors, so it may seed and widen Σ
    /// but never starts a re-solve (its drift would come back as STRIDE's pose). true: e.g. the
    /// robot's own leg/IMU estimator, which may start a re-solve like any witness.
    bool graph_independent = false;
  } witness;

  struct Threads
  {
    int num_threads = 2;                   ///< OpenMP team (worker + 1)
  } threads;

  struct Scan
  {
    double period = 0.1;                   ///< expected scan period [s]
    double period_tolerance = 0.05;        ///< reject if |dt - period| exceeds this [s]
    double drop_tolerance = 0.02;          ///< dt = n * period (n >= 2) within this: dropped scans
    int min_valid_points = 3000;
    double max_point_offset = 0.12;        ///< valid point times in [0, this] [s]
    double time_offset = 0.0;              ///< added to LiDAR stamps: LiDAR clock -> IMU clock [s]
    /// Test data only: snap point times to the nearest k * quantum + phase (simulators that
    /// render geometry at a fixed rate but stamp points continuously). 0 = off (real sensors).
    double time_quantum = 0.0;
    double time_quantum_phase = 0.0;
  } scan;

  struct Clock
  {
    double max_offset = 0.002;             ///< external PTP offset limit (DESIGN: 2 ms) [s]
    double max_skew = 0.002;               ///< arrival-based IMU-LiDAR skew proxy limit [s]
    double window = 2.0;                   ///< rolling-min window for latency estimates [s]
    double stable_time = 2.0;              ///< after a clock fault: stable this long before emitting [s]
    bool check_skew = true;
  } clock;

  struct Range
  {
    double min = 0.3;
    double max = 60.0;
    bool drop_zero_reflectivity = true;
    bool drop_noise_tag = true;            ///< Livox tag bits[1:0] == 01 (high-confidence noise)
  } range;

  struct Voxel
  {
    double base_scale = 0.1;               ///< v = clamp(base_scale * median_range, min, max)
    double base_min = 0.1;
    double base_max = 0.5;
    double ema_alpha = 0.1;                ///< smoothing of the median range
    double initial = 0.3;                  ///< v before the first scan
    double map_ratio = 0.5;                ///< fine map voxel = map_ratio * v (DECISIONS D7)
    double coarse_ratio = 4.0;             ///< coarse map voxel = coarse_ratio * v
    double rebin_threshold = 0.25;         ///< re-bin the map when v drifts by this fraction
    /// Also re-bin when a scan is rejected. The re-bin otherwise runs only on map insertion,
    /// so after a reject the map keeps its old resolution while v drifts on, and the inlier
    /// share falls until a LOST rebuilds it (GrandTour ETH-3: v 0.10 -> 0.14 m). Changes the
    /// map resolution only: no content from the rejected scan enters the map.
    bool rebin_on_reject = true;           ///< on by default (DECISIONS I72)
  } voxel;

  struct Knn
  {
    int k = 10;
    double plane_eps = 1e-3;               ///< regularised eigenvalues (1, 1, plane_eps)
    /// Shape-adaptive normal eigenvalue (DECISIONS I62): eps_i = clamp(adaptive_gain * l0/l1,
    /// plane_eps, adaptive_max) from the neighbourhood's own eigenvalues l0 <= l1, so crisp
    /// planes stay stiff and rough / foliage / line-like neighbourhoods get rounder. 0 = off.
    /// On by default (gain 10, cap 0.1): DECISIONS I62.
    double adaptive_gain = 10.0;
    double adaptive_max = 0.1;
    /// Scan-line neighbourhoods (DECISIONS I64): a point whose neighbours lie on one line
    /// (middle eigenvalue l1 < line_ratio * largest l2) has no surface normal; with sparse
    /// spinning-LiDAR rings such lines are sampling artifacts that move with the sensor. These
    /// points are dropped from registration and the map. 0 = keep all.
    double line_ratio = 0.0;
  } knn;

  struct Imu
  {
    bool enabled = true;
    double min_rate = 200.0;               ///< below this the IMU counts as degraded [Hz]
    double accel_scale = 1.0;              ///< multiply raw accel (Livox publishes g: 9.80665)
    std::string sample_convention = "instant";   ///< instant | interval_mean (DECISIONS I9)
    double time_offset = 0.0;              ///< added to IMU stamps: IMU clock -> LiDAR clock [s]
    double gap_max = 0.02;                 ///< gap inside a scan span -> DESKEW_FALLBACK [s]
    double lost_timeout = 1.0;             ///< no IMU this long -> IMU lost [s]
  } imu;

  /// Declared LiDAR-only operation (imu.enabled false; DECISIONS I65): constant-velocity deskew
  /// and seed are the design, not a fallback. Factors carry LIDAR_ONLY instead of the IMU-loss
  /// flags, the map is updated, and Sigma gets these terms instead of the dropout inflation.
  struct LidarOnly
  {
    double sigma_scale = 2.0;              ///< whole-factor variance multiplier (I65)
    double rot_sigma = 0.01;               ///< + rotation 1 sigma (deskew smear) [rad] (I65)
  } lidar_only;

  struct SelfFilter
  {
    bool enabled = true;
    /// Static body crop box in the base frame: [xmin ymin zmin xmax ymax zmax].
    std::vector<double> body_box = {-0.45, -0.25, -0.20, 0.45, 0.25, 0.20};
    double inflate = 0.03;                 ///< around FK leg capsules [m]
    double link_radius = 0.05;             ///< capsule radius of moving links (URDF bones) [m]
    double foot_radius = 0.04;             ///< sphere radius of moving leaf links (feet) [m]
    double sphere_radius = 1.5;            ///< only points this close to base are tested [m]
    int fk_samples = 11;                   ///< FK evaluations across a scan (interpolated between)
    double joints_timeout = 0.1;           ///< joint states older than this -> static leg box [s]
    /// Conservative leg exclusion box (base frame) used when joints are lost.
    std::vector<double> leg_box = {-0.75, -0.50, -0.70, 0.75, 0.50, 0.10};
    double blocked_radius = 0.5;           ///< blockage monitor radius (sensor frame) [m]
    double blocked_fraction = 0.3;         ///< > this share within radius -> SENSOR_BLOCKED
  } self_filter;

  struct Deskew
  {
    bool enabled = true;
    /// Translation over the scan. "velocity": the seed velocity at t_ref, constant over the scan.
    /// "odom_pose": the base positions of graph odometry at each point time (follows the
    /// vertical bounce of a gait inside the scan); only when the graph seeded the translation,
    /// else "velocity". Rule 1: graph odometry already feeds the seed and the deskew velocity.
    std::string translation = "velocity";
  } deskew;

  struct Seed
  {
    double graph_timeout = 0.5;            ///< graph odometry older than this is not used [s]
    /// Graph gate (the graph is an external estimate and can diverge): its LiDAR velocity must
    /// match LO's own displacement over its last >= 0.4 s window, as a mean velocity [m/s] ...
    double graph_max_dev = 0.15;
    double graph_holdoff = 2.0;            ///< ... else it is ignored for this long [s]
    /// Compare only along translation directions LO observed in that window (DECISIONS I54).
    /// Along a degenerate direction LO's "velocity" is its own seed fed back, so comparing it
    /// gated the graph out exactly when it was the only information (SBB-1 platform slide).
    bool graph_gate_observable = true;    ///< on by default since I60
    /// When the graph's pose fails the gate (a pose step, SBB-1 at 174 s) but its own twist
    /// still matches LO's observed velocity, seed the translation from the twist instead of
    /// falling back to LO's velocity; the hold-off still applies to the pose (DECISIONS I61).
    bool graph_twist_fallback = true;     ///< on by default (DECISIONS I61)
    /// LO-velocity fallback: in translation directions LO did not observe, decay the fallback
    /// velocity with this time constant since the graph was last usable [s]; 0 = off (I61).
    double fallback_decay_tau = 1.0;
  } seed;

  struct Gicp
  {
    int coarse_iters = 5;
    int fine_iters = 15;
    int freeze_after = 10;                 ///< correspondences frozen from this iteration on
    double rot_eps = 1e-4;                 ///< convergence [rad]
    double trans_eps = 1e-4;               ///< convergence [m]
    int coarse_search = 7;                 ///< voxel neighbourhood 1 | 7 | 27
    int fine_search = 27;                  ///< fine voxels are 0.5 v: search 3x3x3 (DECISIONS D7)
    double damping = 1e-6;                 ///< Gauss-Newton diagonal damping
    double orientation_min_cos = 0.0;      ///< far-side rejection: dot(n_src, n_voxel) < this
    double normal_consistency_min = 0.5;   ///< voxel normal used only if |sum n|/count >= this
    int min_points = 300;                  ///< fewer registration points -> REJECT
  } gicp;

  struct Gate
  {
    double initial = 1.0;                  ///< KISS-style adaptive tau [m]
    double min = 0.1;
    double max = 2.0;
    double sigma_factor = 3.0;             ///< tau = sigma_factor * sigma_dev
    double min_motion = 0.02;              ///< model deviation counted only above this motion per scan [m]
    double voxel_floor = 1.0;              ///< effective tau >= voxel_floor * fine voxel size
  } gate;

  struct Kernel
  {
    double scale_ratio = 1.0 / 3.0;        ///< Geman-McClure scale = scale_ratio * tau
  } kernel;

  struct Integrity
  {
    double inlier_min = 0.5;
    double residual_ratio_max = 2.0;       ///< residual RMS vs running median
    int residual_window = 50;
    int residual_warmup = 10;              ///< scans before the residual check applies
    double gyro_rot_max_deg = 3.0;         ///< gate only
    /// A graph-seeded scan that fails the seed-deviation check is checked once more against LO's
    /// own velocity prediction; if it passes there, it is accepted as a fallback-seeded scan
    /// (SEED_FALLBACK | SEED_NO_GRAPH: the fallback Σ scale and the graph-difference cover
    /// apply). For graph pose jumps the gate cannot see (GrandTour ALB-2, ARC-5: 26-45 cm in
    /// 0.1 s while the solve agreed with GT to 1-3 cm). Other scans are unaffected.
    bool seed_dev_lo_check = true;        ///< on by default (DECISIONS I70)
    /// After a reject, the check interval starts at the last accepted scan and so keeps a
    /// one-interval gyro error (an impact: GrandTour ARC-2, 1.3 deg in 0.1 s) in every later
    /// check. Over such an interval the limit grows by scale * cov.gap_rot_deg_per_s *
    /// (dt - scan.period), never above the rotation sigma the gap factor will carry. 0 = off.
    double gyro_gap_scale = 1.0;          ///< on by default (I71); needs cov.gap_rot_deg_per_s > 0
    double v_max = 2.5;                    ///< [m/s]
    double w_max = 4.0;                    ///< [rad/s]
    double seed_dev_trans = 0.3;           ///< [m]
    double seed_dev_rot_deg = 10.0;
    double step_max_trans = 0.5;           ///< single solver step (blow-up) [m]
    double step_max_rot_deg = 10.0;
    double imu_lost_plausibility_scale = 0.5;   ///< DECISIONS I3
  } integrity;

  struct Degeneracy
  {
    double lambda_min = 0.02;              ///< point-to-plane eig/N: synth corridor <0.01, crowd p01 0.045
    int max_directions = 3;
    double sigma_trans = 1.0;              ///< sigma along degenerate directions [m]
    double sigma_rot = 0.5;                ///< [rad]
  } degeneracy;

  struct Cov
  {
    double kappa = 20.0;                   ///< tune so mean NEES ~ 6
    double floor_rot_deg = 0.05;           ///< 1 sigma per axis
    double floor_trans = 0.005;            ///< 1 sigma per axis [m]
    double fallback_scale = 4.0;           ///< deskew fallback / IMU lost / blocked inflation
    double fallback_rot_sigma = 0.05;      ///< + rotation 1 sigma when deskewed without gyro [rad]
    /// Weakly observed directions (lambda_min <= eig/N < weak_lambda): + weak_sigma^2 at
    /// lambda_min, fading to 0 at weak_lambda (scaled units, DECISIONS I31). 0 = off.
    double weak_lambda = 0.2;
    double weak_sigma = 0.025;
    // ---- condition-dependent inflation (DECISIONS I46; all off by default = bit-identical) ----
    /// Variance multiplier when graph odometry has been received but the translation seed came
    /// from LO's own velocity (graph gated, SEED_NO_GRAPH): the fallback loop is less reliable.
    double seed_fallback_scale = 1.0;
    /// + 1 sigma per radian LO turned in one scan period (LO's own registered rotation, not the
    /// gyro: hard rule 1). Rotation [rad/rad] and translation [m/rad]. Deskew and correspondence
    /// errors grow with the rotation during the scan (GrandTour: FA rate 1 % < 5 deg/s, 10 % > 20).
    double rate_rot = 0.0;
    double rate_trans = 0.0;
    /// Translation consistency with graph odometry (DECISIONS I49): when LO's step and the
    /// graph's step over the same interval differ by more than graph_check_min [m], add
    /// (graph_check_scale * difference)^2 to the translation variance. Only ever inflates; it is
    /// applied even while the graph seed is gated. 0 = off. Default 4 cm (I55 floor, I60).
    double graph_check_min = 0.04;
    double graph_check_scale = 1.0;
    /// Rotation counterpart of graph_check_min [deg] (DECISIONS I55; 0 = off): rotation sigma
    /// += graph_check_scale * the angle difference. Applies to graph odometry and to every
    /// witness source; only ever inflates. Default 0.4 deg (I60).
    double graph_check_rot_min_deg = 0.4;
    /// Factors that span rejected scans or follow a recovery: + (q * (t_j - t_i))^2 per axis.
    double gap_trans_per_s = 0.0;           ///< [m/s]
    double gap_rot_deg_per_s = 0.0;         ///< [deg/s]
    /// Degenerate directions: also add leak^2 * their variance across the other directions, so a
    /// slightly misaligned degenerate axis does not push its large error into claimed-precise ones.
    double degenerate_leak = 0.0;
    /// Leaving a degenerate stretch (corridor exit): the first scans that see the end wall snap
    /// the drift accumulated along the formerly degenerate direction into one step, which may
    /// be against map content inserted at drifted poses. For post_degenerate_time [s] after
    /// the last degenerate scan, add (post_degenerate_scale * c)^2 along each of its degenerate
    /// directions, c = the larger deviation along it of the solve from the seed and of the step
    /// from the motion at the last degenerate scan. 0 = off.
    double post_degenerate_time = 2.0;
    double post_degenerate_scale = 1.0;
  } cov;

  struct Map
  {
    double insert_dist = 0.1;              ///< [m]
    double insert_rot_deg = 2.0;
    int max_pts_voxel = 20;
    double radius = 80.0;                  ///< [m]
    double ttl = 30.0;                     ///< unseen voxels removed after this [s]
    /// Persistent 1 km map (FAST-LIO style, DECISIONS I56; on by default since I60). Off: the
    /// 30 s map (`ttl`, `radius`), everything below unused. On: voxels kept past `ttl` (all, or
    /// only once confirmed static), cube crop instead of `radius`, farthest-first eviction,
    /// free-space carving, old-map guard; re-binning as in the 30 s map.
    bool persistent = true;
    double cube_half = 500.0;              ///< L-inf crop around the robot [m]
    /// Re-binning costs ~0.5 ms per 1000 voxels (laptop): optionally allowed only while the fine
    /// level holds fewer voxels. Default unlimited: a voxel size frozen too fine broke KAEB-1/3
    /// (chain breaks), a cap of 150k still broke KAEB-3.
    int rebin_max_voxels = 100000000;
    /// Old content kept if observed in confirm_scans scans over confirm_span. Default 1 / 0 =
    /// keep all (carving still removes what was seen through): most accurate on GrandTour
    /// (1.12x vs 1.19x FAST-LIO2 for 5 / 3 s, DECISIONS I56).
    int confirm_scans = 1;
    double confirm_span = 0.0;             ///< [s]
    double observe_period = 0.2;           ///< count at most one observation per period [s]
    int carve_rays = 512;                  ///< free-space rays per inserted scan (0 = off)
    double carve_max_range = 40.0;         ///< [m]
    double carve_margin_voxels = 2.0;      ///< stop this many voxels before the endpoint
    double carve_margin_range = 0.02;      ///< ... plus this share of the range
    int carve_min_misses = 3;              ///< carved: misses >= this and misses > hits
    /// Old-map guard: when more than this share of the inliers lie on old content (last hit
    /// before map.ttl), solve again on young content only; Σ covers guard_scale x the gap.
    double guard_old_share = 0.05;         ///< 0 = guard off
    double guard_scale = 3.0;
    double guard_fail_trans = 0.10;        ///< young-only solve failed: Σ += this² [m]
    double guard_fail_rot_deg = 1.0;       ///< ... and this² [deg]
  } map;

  /// Long-lived, safety-checked second map tier (docs/long_map.md, DECISIONS I53).
  /// Off by default: with enable = false nothing below is used and the output is unchanged.
  struct LongMap
  {
    bool enable = false;
    double horizon = 300.0;                ///< submaps older than this are dropped [s]
    double voxel = 0.4;                    ///< long-map leaf [m] (fixed, not re-binned)
    double submap_time = 15.0;             ///< new submap after this time [s]
    double submap_dist = 15.0;             ///< ... or this path length [m]
    int max_pts_voxel = 20;
    int promote_min_scans = 5;             ///< persistence filter: scans observing a voxel
    double promote_min_span = 3.0;         ///< ... spanning at least this [s]
    double candidate_ttl = 10.0;           ///< unpromoted voxels unseen this long are dropped [s]
    int carve_rays = 512;                  ///< free-space rays per clean scan
    double carve_max_range = 40.0;         ///< [m]
    int carve_margin_voxels = 1;           ///< rays stop this many voxels before the hit
    double carve_margin_range = 0.01;      ///< ... plus this share of the range
    double miss_ratio = 0.5;               ///< voxel unusable if misses > ratio * hits
    double remove_ratio = 2.0;             ///< voxel removed if misses >= ratio * hits
    int min_misses = 3;                    ///< misses needed before either rule applies
    double drift_rot_deg_per_100m = 0.66;  ///< drift model: heading [deg / 100 m path]
    double drift_trans_per_100m = 1.0;     ///< drift model: translation [m / 100 m path]
    /// Share of the drift-model variance added to each old voxel in the long cost (1 = all; the
    /// chi^2 gate always uses the full drift model). Map drift is one rigid offset, not
    /// independent per-voxel noise: the full value hides it from the long registration.
    double drift_weight = 1.0;
    int min_long_corr = 300;               ///< long-only correspondences needed to use it
    double min_long_ratio = 0.05;          ///< ... as a share of the subsampled cloud
    int iters = 8;                         ///< long-map Gauss-Newton iterations
    /// Association: 0 recent_first (long map only where the recent map has nothing), 1 nearest
    /// voxel of either tier, 2 long_first (a usable long voxel wins, like a persistent map).
    int association = 2;
    double inlier_min = 0.5;               ///< inlier ratio of the two-tier registration
    double bias_min = 0.02;                ///< per-submap residual bias limit [m]
    double bias_sigma = 3.0;               ///< ... and in standard errors
    double submap_inlier_min = 0.5;        ///< per-submap long-correspondence inlier ratio
    int submap_min_corr = 30;              ///< correspondences for a per-submap verdict
    int blacklist_scans = 50;              ///< failed submap disabled this many scans
    int readmit_passes = 5;                ///< consecutive passes needed to come back
    double chi2 = 22.46;                   ///< consistency gate (6 dof, p = 0.999)
    double cv_gate_trans = 0.1;            ///< motion prior gate [m]
    double cv_gate_rot_deg = 2.0;
    double gain = 0.05;                    ///< share of the projected disagreement applied per scan
    double max_corr_trans = 0.002;         ///< largest correction per scan [m]
    double max_corr_rot_deg = 0.02;        ///< largest correction per scan [deg]
    double cov_scale = 9.0;                ///< Σ += scale * correction^2 (9 = 3 sigma)
    int watchdog_window = 100;             ///< scans
    double watchdog_trans = 0.1;           ///< |net applied correction| over the window before a flush [m]
    double watchdog_rot_deg = 1.0;         ///< (both below window x clamp: 0.2 m, 2 deg)
    double watchdog_fail_ratio = 0.3;      ///< gate failures / attempts before a flush
    int watchdog_min_attempts = 20;
    double flush_cooldown = 10.0;          ///< no long-map use or insert after a flush [s]
    double scene_overlap_drop = 0.5;       ///< suspend if overlap < this * its running median
    double scene_conflict_ratio = 0.2;     ///< suspend if this share of rays cross usable voxels
  } long_map;

  struct Emit
  {
    std::string mode = "overlap";          ///< overlap | request (DECISIONS D1)
    double overlap_new_kf = 0.9;           ///< emit when overlap drops below
    double request_tolerance = 0.002;      ///< request may lie this far outside a scan span [s]
    double request_max_age = 1.0;          ///< pending requests older than the newest by this are missed [s]
  } emit;

  struct Lost
  {
    int consecutive_rejects = 5;
  } lost;

  struct Recovery
  {
    double timeout = 2.0;                  ///< then reset map + new chain [s]
    double gate = 4.0;                     ///< wide gate of the recovery coarse match [m]
    int coarse_iters = 10;
    /// A recovery after a longer gap since the last accepted scan starts a new chain: the
    /// wide-gate match is not trusted to bridge it (DECISIONS I38) [s]
    double max_bridge = 2.0;
    /// Re-INIT after a lost chain keeps the old map and places the new chain by a solve against
    /// it (DECISIONS I77), instead of a fresh map at the dead-reckoned pose. The chain still
    /// breaks: no factor crosses the gap. A placement that fails its checks, or a second
    /// re-INIT before keep_map_min_scans tracked scans, falls back to the fresh map.
    bool keep_map = false;
    int keep_map_min_scans = 20;
    double keep_map_inlier_scale = 0.5;    ///< placement needs inliers >= this x integrity.inlier_min
  } recovery;

  struct Degraded
  {
    double clear_time = 1.0;               ///< DEGRADED -> TRACKING after this long clean [s]
  } degraded;

  /// Cold INIT while moving (DECISIONS I76): if no standstill window completed within
  /// moving_after of the first scan, gyro bias and gravity come from motion instead (LO rotation
  /// steps vs the raw gyro; the accelerometer mean rotated by LO), and INIT finishes from there.
  /// A still stretch of moving_restart restarts that clock (I78/I79): a stand-up after a pause
  /// is waited out, single still scans of a slow walk are not.
  struct Init
  {
    double moving_after = 2.0;             ///< [s] since the first scan or the last still stretch; 0 = off
    double moving_restart = 0.5;           ///< still stretch that restarts moving_after [s]; 0 = any still scan
    double moving_window = 1.5;            ///< motion window for bias + gravity [s]
    double moving_bias_tol = 0.005;        ///< bias of the two window halves must agree [rad/s]
  } init;

  struct Standstill
  {
    double min_duration = 1.0;             ///< [s]
    double block_duration = 0.2;           ///< block means (DECISIONS I2) [s]
    double joint_vel_max = 0.05;           ///< block mean of |qd| [rad/s]
    double lo_motion_max = 0.001;          ///< mean LO translation per scan over a window [m]
    double lo_rot_max_deg = 0.05;          ///< mean LO rotation per scan over a window
    double gross_factor = 20.0;            ///< per-scan gate = gross_factor * the limits above
    double gyro_max = 0.05;                ///< block mean |gyro - bias| sanity [rad/s]
    double bias_alpha = 0.5;               ///< weight of a new standstill window in TRACKING
    bool use_joints = true;
  } standstill;

  struct ExtrinsicsCfg
  {
    std::string source = "tf";             ///< tf | params (stride_ros); stride_core always uses the values
    std::vector<double> base_lidar = {0, 0, 0, 0, 0, 0, 1};   ///< x y z qx qy qz qw
    std::vector<double> lidar_imu = {0, 0, 0, 0, 0, 0, 1};
  } extrinsics;
};

/// Rigid transforms from the extrinsics section.
Extrinsics extrinsicsFromConfig(const Config & c);

/// Every violated constraint (range, ordering, enum value, quaternion norm, ...); empty = valid.
std::vector<std::string> validate(const Config & c);

/// FNV-1a 64-bit over "name=value;" of every parameter in schema order.
std::uint64_t configHash(const Config & c);

/// "name=value" lines in schema order (logging, black box metadata).
std::string configDump(const Config & c);

}  // namespace stride
