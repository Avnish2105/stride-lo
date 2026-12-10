// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Per-scan outputs of stride::Pipeline::process().
#pragma once

#include <array>
#include <cstdint>

#include "stride_core/types/flags.hpp"
#include "stride_core/types/se3.hpp"
#include "stride_core/types/time.hpp"

namespace stride {

/// One LoFactor (base frame, GTSAM tangent order, right perturbation).
struct FactorOut
{
  TimeNs t_i{0};
  TimeNs t_j{0};
  std::uint64_t chain_id{0};
  SE3 T_ij;                                ///< base_i -> base_j
  Mat6 covariance{Mat6::Identity()};       ///< [rx ry rz tx ty tz]
  std::uint8_t health{health::OK};
  Vec6 hessian_eigenvalues{Vec6::Zero()};  ///< ascending, normalised by point count
  /// unit vectors, base frame; zero if unused. Explicitly zeroed: `{}` leaves Eigen vectors
  /// uninitialised, which published garbage in unused slots (found by TSan in CI).
  std::array<Vec6, 3> degenerate_directions{Vec6::Zero(), Vec6::Zero(), Vec6::Zero()};
  int num_degenerate{0};
  float inlier_ratio{0.f};
  float residual_rms{0.f};
  std::uint32_t flags{0};
};

/// Factors produced by one pipeline call, in time order (late request answers first).
struct FactorList
{
  static constexpr int kCapacity = 16;
  std::array<FactorOut, kCapacity> items{};
  int size{0};

  bool empty() const {return size == 0;}
  bool full() const {return size >= kCapacity;}
  void clear() {size = 0;}
  void push(const FactorOut & f) {if (!full()) {items[static_cast<std::size_t>(size++)] = f;}}
  const FactorOut * begin() const {return items.data();}
  const FactorOut * end() const {return items.data() + size;}
  const FactorOut & back() const {return items[static_cast<std::size_t>(size - 1)];}
};

/// Wall-clock cost per stage [ms] (diagnostics only, never used in a decision).
struct StageTimings
{
  double validate{0}, self_filter{0}, downsample{0}, deskew{0}, covariance{0}, seed{0},
    registration{0}, integrity{0}, map{0}, emit{0}, total{0}, long_map{0};
  double extra_solves{0};   ///< old-map guard + moving-object re-solve (I56, I57)
};

struct ScanResult
{
  TimeNs t_ref{0};                ///< reference time the scan was deskewed to
  TimeNs t_start{0};
  TimeNs t_end{0};
  Verdict verdict{Verdict::SKIPPED};
  RejectReason reason{RejectReason::NONE};
  HealthState state{HealthState::INIT};   ///< state after this scan
  std::uint64_t chain_id{0};
  bool pose_valid{false};
  SE3 T_odom_lidar;               ///< LO odom frame (debug only)
  SE3 T_odom_base;
  Vec3 v_base{Vec3::Zero()};      ///< debug twist (base axes)
  Vec3 w_base{Vec3::Zero()};
  FactorList factors;             ///< emitted by this call (late request answers come first)
  std::uint32_t flags{0};
  bool map_updated{false};
  int num_raw{0};
  int num_valid{0};
  int num_filtered{0};            ///< removed by the self-filter
  int num_registration{0};
  int num_orientation_rejected{0};   ///< far-side normal rejections in the fine stage (debug)
  int num_line_points{0};     ///< removed as scan-line neighbourhoods (knn.line_ratio, I64)
  int iterations_coarse{0};
  int iterations_fine{0};
  int num_degenerate{0};
  Vec6 eigenvalues{Vec6::Zero()};  ///< normalised, scaled Hessian eigenvalues (fine stage)
  double inlier_ratio{0};
  double residual_rms{0};
  double voxel_size{0};           ///< adaptive base voxel v
  double gate{0};                 ///< adaptive tau used by the fine stage
  double near_fraction{0};        ///< share of returns within the blockage radius
  double seed_dev_trans{0};       ///< |registration - seed| [m] (debug)
  double seed_dev_rot_deg{0};
  /// Base-frame motion since the last accepted scan, [rx ry rz tx ty tz] (debug; set whenever a
  /// registration ran, also on REJECT): the solve and the seed, over step_dt [s] (0: no previous).
  Vec6 solve_step_base{Vec6::Zero()};
  Vec6 seed_step_base{Vec6::Zero()};
  double step_dt{0};
  double post_degenerate_sigma{0};   ///< corridor-exit cover, first recent degenerate dir (debug)
  double max_step_trans{0};       ///< largest solver step [m] (debug)
  double max_step_rot_deg{0};
  double gyro_dev_deg{-1};        ///< |LO vs gyro rotation| of the gyro check [deg] (debug; -1 not run, -2 IMU not covering)
  double gyro_dt{0};              ///< interval of the gyro check [s] (debug)
  double graph_dev_m{-1};         ///< |LO step - graph step| [m] (debug; -1 not available)
  double witness_dev_m{-1};       ///< max over graph + witnesses, translation [m] (debug)
  double witness_dev_deg{-1};     ///< max over graph + witnesses, rotation [deg] (debug)
  double old_share{-1};           ///< persistent map: inlier share on old content (-1 n/a)
  int resolve{0};                 ///< moving-object re-solve: 0 none, 1 accepted, -1 attempted, failed
  double guard_dev_m{-1};         ///< old-map guard: |T - T_young| translation [m] (-1 n/a)
  double guard_dev_deg{-1};       ///< ... rotation [deg]
  double imu_head_ms{0};          ///< newest IMU sample - t_ref [ms] (debug)
  double scan_end_ms{0};          ///< scan end - t_ref [ms] (debug)
  StageTimings timings;
  // long map (I53; long_status 0 = off / not eligible)
  std::uint8_t long_status{0};    ///< stride::LongStatus
  bool long_inserted{false};      ///< scan was added to the long map (clean)
  bool long_flushed{false};       ///< watchdog flushed the long map on this scan
  int long_overlap{0};            ///< long-only correspondences at T_r
  int long_inliers{0};
  double long_chi2{0};
  Vec6 long_delta_raw{Vec6::Zero()};      ///< log(T_r^-1 T_l) [rot, trans]
  Vec6 long_delta_applied{Vec6::Zero()};
  int long_failed_submap{-1};
  double long_conflict_ratio{0};  ///< free-space conflicts of the last carving
  double long_dynamic_ratio{0};   ///< misses per ray of the last carving
};

}  // namespace stride
