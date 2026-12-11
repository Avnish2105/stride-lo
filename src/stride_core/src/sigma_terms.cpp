// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/types/sigma_terms.hpp"

#include "stride_core/config/config.hpp"

namespace stride {

double sigmaTermCoefficient(std::uint8_t id, const Config & c)
{
  auto sq = [](double x) {return x * x;};
  switch (id) {
    case sigma_term::HESS: return c.cov.kappa;
    case sigma_term::WEAK: return sq(c.cov.weak_sigma);
    case sigma_term::LEAK: return sq(c.cov.degenerate_leak);
    case sigma_term::FLOOR_R: return sq(c.cov.floor_rot_deg * kDegToRad);
    case sigma_term::FLOOR_T: return sq(c.cov.floor_trans);
    case sigma_term::FB_ROT: return sq(c.cov.fallback_rot_sigma);
    case sigma_term::LO_ROT: return sq(c.lidar_only.rot_sigma);
    case sigma_term::RATE_R: return sq(c.cov.rate_rot);
    case sigma_term::RATE_T: return sq(c.cov.rate_trans);
    case sigma_term::COVER_R:
    case sigma_term::COVER_T: return sq(c.cov.graph_check_scale);
    case sigma_term::POSTDEG: return sq(c.cov.post_degenerate_scale);
    case sigma_term::GUARD_R:
    case sigma_term::GUARD_T: return sq(c.map.guard_scale);
    case sigma_term::GUARD_FAIL_R: return sq(c.map.guard_fail_rot_deg * kDegToRad);
    case sigma_term::GUARD_FAIL_T: return sq(c.map.guard_fail_trans);
    case sigma_term::GAP_R: return sq(c.cov.gap_rot_deg_per_s * kDegToRad);
    case sigma_term::GAP_T: return sq(c.cov.gap_trans_per_s);
    default: return 1.0;   // DEG, FIXED
  }
}

double sigmaTermMultiplier(std::uint8_t mask, const Config & c)
{
  double m = 1.0;
  if (mask & sigma_term::M_FALLBACK) {m *= c.cov.fallback_scale;}
  if (mask & sigma_term::M_LIDAR_ONLY) {m *= c.lidar_only.sigma_scale;}
  if (mask & sigma_term::M_SEED_FALLBACK) {m *= c.cov.seed_fallback_scale;}
  if (mask & sigma_term::M_RESOLVE) {m *= c.witness.resolve_sigma_scale;}
  return m;
}

Mat6 evaluateSigmaTerms(const SigmaTerms & t, const Config & cfg)
{
  Mat6 S = Mat6::Zero();
  for (int k = 0; k < t.n; ++k) {
    const auto i = static_cast<std::size_t>(k);
    S += sigmaTermCoefficient(t.id[i], cfg) * sigmaTermMultiplier(t.mult[i], cfg) * t.M[i];
  }
  return S;
}

}  // namespace stride
