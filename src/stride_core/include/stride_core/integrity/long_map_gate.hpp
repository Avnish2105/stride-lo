// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Long-map safety gate (docs/long_map.md §4, DECISIONS I53): decides per scan whether
// the two-tier result may move the recent-only pose T_r, by how much, and with what extra Σ.
// Every check can only fall back to T_r / Σ_r (today's answer). The watchdog flushes the long
// map when its disagreement or failure rate is too high. No IMU information is used anywhere.
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "stride_core/config/config.hpp"
#include "stride_core/map/long_map.hpp"
#include "stride_core/registration/registration.hpp"
#include "stride_core/util/rolling.hpp"

namespace stride {

/// Outcome of the long-map path for one scan (first reason wins, in this order).
enum class LongStatus : std::uint8_t {
  OFF = 0,          ///< feature disabled, or the scan is not eligible (not a clean ACCEPT)
  EMPTY,            ///< no promoted long-map voxels yet
  COOLDOWN,         ///< after a flush
  SUSPENDED,        ///< scene change (free-space conflicts / overlap drop)
  NO_OVERLAP,       ///< too few long-only correspondences at T_r
  NOT_CONVERGED,    ///< numerical / blow-up / no convergence
  LOW_INLIERS,
  SUBMAP,           ///< a contributing submap has biased residuals or a low inlier ratio
  MOTION_PRIOR,     ///< T_l jumps vs the LiDAR-only constant-velocity prediction, T_r does not
  CHI2,             ///< T_l inconsistent with T_r beyond noise + expected drift
  USED,             ///< correction applied
  COUNT
};
const char * toString(LongStatus s);

struct LongDecision
{
  LongStatus status{LongStatus::OFF};
  Vec6 delta_raw{Vec6::Zero()};     ///< log(T_r^-1 T_l), [rot, trans], LiDAR frame
  Vec6 delta_applied{Vec6::Zero()}; ///< projected and clamped correction actually applied
  double chi2{0.0};
  int failed_submap{-1};
  bool flush{false};                ///< watchdog asks for a flush
};

class LongMapGate
{
public:
  explicit LongMapGate(const Config & cfg);

  void reset();
  /// Start of the cooldown after a flush.
  void noteFlush(TimeNs t);
  bool inCooldown(TimeNs t) const {return has_flush_ && t < cooldown_until_;}
  /// Scene-change suspension from the latest carving statistics.
  bool suspended(const CarveStats & last_carve) const;

  /// Checks E3-E5, F1, G2-G4 on a converged-or-not two-tier result `l` (attempted).
  /// cov_r: Σ_r (LiDAR frame, as reported today). deg_r: degeneracy of the recent-only fine
  /// stage. has_pred / T_pred: constant-velocity prediction from STRIDE's own past poses.
  LongDecision decide(const LongAlignResult & l, const Registration & reg, LongMap & lm,
    const SE3 & T_r, const Mat6 & cov_r, const DegeneracyInfo & deg_r, double tau,
    bool has_pred, const SE3 & T_pred);

  /// Watchdog bookkeeping for an attempted scan; returns true if the long map must be flushed.
  /// R: odom <- LiDAR rotation of the scan (net corrections are summed in the odom frame).
  bool watchdog(const LongDecision & d, const SO3 & R);

  /// Readmission evaluation of submaps on probation at the final pose.
  void evaluateProbation(const Registration & reg, LongMap & lm, const SE3 & T, double tau);

private:
  bool submapFails(const Submap & s, double kernel_c) const;

  Config cfg_;
  Config::LongMap lc_;
  struct Entry
  {
    bool failed{false};
    Vec3 t{Vec3::Zero()}, r{Vec3::Zero()};   ///< applied correction, odom frame
  };
  std::vector<Entry> ring_;
  std::size_t ring_next_{0}, ring_size_{0};
  RollingWindow overlap_;
  bool has_flush_{false};
  TimeNs cooldown_until_{0};
};

}  // namespace stride
