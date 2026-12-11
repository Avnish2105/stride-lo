// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Debug-only decomposition of a factor covariance into its terms (calibration tooling).
//
// Every Σ term STRIDE adds is a fixed matrix times a coefficient that comes from the config
// (kappa, a sigma squared, ...), possibly times the multipliers that were active on that frame
// (fallback_scale, ...). The frame changes in the emitter are linear, so the emitted covariance is
//   Σ = sum_k  coefficient(id_k) * product(multipliers in mask_k) * M_k
// exactly. With the decomposition on (Pipeline::setSigmaTerms, lo_replay --sigma-terms), every
// emitted factor also records its terms; calibration scripts rebuild Σ for other coefficients
// without a replay. Off by default; it never changes a decision or an output. Fixed capacity,
// no heap allocation.
#pragma once

#include <array>
#include <cstdint>

#include "stride_core/types/se3.hpp"
#include "stride_core/types/time.hpp"

namespace stride {

struct Config;

namespace sigma_term {
/// Term ids. The coefficient of each is listed; "1" = fixed (not a calibration knob here).
enum Id : std::uint8_t
{
  HESS = 0,        ///< sigma2 * H^-1 on the observable directions; coefficient cov.kappa
  WEAK,            ///< weak-direction shape (I31); cov.weak_sigma^2
  DEG,             ///< degenerate directions (degeneracy.sigma_rot/trans); 1
  LEAK,            ///< degenerate cone (I46); cov.degenerate_leak^2
  FLOOR_R,         ///< identity on rotation; (cov.floor_rot_deg [rad])^2
  FLOOR_T,         ///< identity on translation; cov.floor_trans^2
  FB_ROT,          ///< identity on rotation; cov.fallback_rot_sigma^2
  LO_ROT,          ///< identity on rotation; lidar_only.rot_sigma^2
  RATE_R,          ///< theta^2 identity on rotation; cov.rate_rot^2
  RATE_T,          ///< theta^2 identity on translation; cov.rate_trans^2
  COVER_R,         ///< graph/witness difference^2 on rotation (I49/I55); cov.graph_check_scale^2
  COVER_T,         ///< ... on translation; cov.graph_check_scale^2
  POSTDEG,         ///< corridor exit (I66); cov.post_degenerate_scale^2
  GUARD_R,         ///< old-map guard gap^2 on rotation (I56); map.guard_scale^2
  GUARD_T,         ///< ... on translation; map.guard_scale^2
  GUARD_FAIL_R,    ///< identity on rotation; (map.guard_fail_rot_deg [rad])^2
  GUARD_FAIL_T,    ///< identity on translation; map.guard_fail_trans^2
  GAP_R,           ///< span^2 identity on rotation (I46); (cov.gap_rot_deg_per_s [rad])^2
  GAP_T,           ///< span^2 identity on translation; cov.gap_trans_per_s^2
  FIXED,           ///< anything else (anchor variance, long-map term); 1
  COUNT
};

/// Multiplier bits: the term was multiplied by these scales.
enum Mult : std::uint8_t
{
  M_FALLBACK = 1,        ///< cov.fallback_scale
  M_LIDAR_ONLY = 2,      ///< lidar_only.sigma_scale
  M_SEED_FALLBACK = 4,   ///< cov.seed_fallback_scale
  M_RESOLVE = 8,         ///< witness.resolve_sigma_scale
};
}  // namespace sigma_term

/// Terms of one covariance. Same (id, mask) entries are merged.
struct SigmaTerms
{
  static constexpr int kMax = 40;
  int n{0};
  bool overflow{false};
  std::array<std::uint8_t, kMax> id{};
  std::array<std::uint8_t, kMax> mult{};
  std::array<Mat6, kMax> M{};

  void clear() {n = 0; overflow = false;}

  void add(std::uint8_t term, std::uint8_t mask, const Mat6 & m)
  {
    for (int k = 0; k < n; ++k) {
      const auto i = static_cast<std::size_t>(k);
      if (id[i] == term && mult[i] == mask) {M[i] += m; return;}
    }
    if (n >= kMax) {overflow = true; return;}
    const auto i = static_cast<std::size_t>(n++);
    id[i] = term;
    mult[i] = mask;
    M[i] = m;
  }
  void addRot(std::uint8_t term, double s2)
  {
    Mat6 m = Mat6::Zero();
    m.topLeftCorner<3, 3>() = s2 * Mat3::Identity();
    add(term, 0, m);
  }
  void addTrans(std::uint8_t term, double s2)
  {
    Mat6 m = Mat6::Zero();
    m.bottomRightCorner<3, 3>() = s2 * Mat3::Identity();
    add(term, 0, m);
  }
  /// every term so far was multiplied by the scale of `bit`
  void multiply(std::uint8_t bit)
  {
    for (int k = 0; k < n; ++k) {mult[static_cast<std::size_t>(k)] |= bit;}
  }
  /// frame change: M -> A M A^T
  void transform(const Mat6 & A)
  {
    for (int k = 0; k < n; ++k) {
      Mat6 & m = M[static_cast<std::size_t>(k)];
      m = A * m * A.transpose();
    }
  }
  /// add the terms of `o` after the frame change A
  void addTransformed(const SigmaTerms & o, const Mat6 & A)
  {
    for (int k = 0; k < o.n; ++k) {
      const auto i = static_cast<std::size_t>(k);
      add(o.id[i], o.mult[i], A * o.M[i] * A.transpose());
    }
    overflow = overflow || o.overflow;
  }
};

/// Coefficient of term `id` under `cfg` (see sigma_term::Id).
double sigmaTermCoefficient(std::uint8_t id, const Config & cfg);
/// Product of the scales in `mask` under `cfg`.
double sigmaTermMultiplier(std::uint8_t mask, const Config & cfg);
/// Σ rebuilt from the terms under `cfg` (tests, calibration self-check).
Mat6 evaluateSigmaTerms(const SigmaTerms & t, const Config & cfg);

/// One emitted factor's decomposition.
struct SigmaTermsRecord
{
  TimeNs t_i{0};
  TimeNs t_j{0};
  SE3 T_ij;
  std::uint32_t flags{0};
  std::uint8_t health{0};
  Mat6 covariance{Mat6::Zero()};
  SigmaTerms terms;
};

/// Records of the factors emitted since the last clear() (fixed capacity; oldest kept).
struct SigmaTermsLog
{
  static constexpr int kCapacity = 32;
  std::array<SigmaTermsRecord, kCapacity> items{};
  int size{0};
  std::uint64_t dropped{0};

  void clear() {size = 0;}
  SigmaTermsRecord * next()
  {
    if (size >= kCapacity) {++dropped; return nullptr;}
    return &items[static_cast<std::size_t>(size++)];
  }
};

}  // namespace stride
