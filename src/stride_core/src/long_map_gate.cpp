// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/integrity/long_map_gate.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

namespace stride {

const char * toString(LongStatus s)
{
  switch (s) {
    case LongStatus::OFF: return "off";
    case LongStatus::EMPTY: return "empty";
    case LongStatus::COOLDOWN: return "cooldown";
    case LongStatus::SUSPENDED: return "suspended";
    case LongStatus::NO_OVERLAP: return "no_overlap";
    case LongStatus::NOT_CONVERGED: return "not_converged";
    case LongStatus::LOW_INLIERS: return "low_inliers";
    case LongStatus::SUBMAP: return "submap";
    case LongStatus::MOTION_PRIOR: return "motion_prior";
    case LongStatus::CHI2: return "chi2";
    case LongStatus::USED: return "used";
    case LongStatus::COUNT: break;
  }
  return "?";
}

LongMapGate::LongMapGate(const Config & cfg)
: cfg_(cfg),
  lc_(cfg.long_map),
  ring_(static_cast<std::size_t>(std::max(1, cfg.long_map.watchdog_window))),
  overlap_(cfg.long_map.enable ? 50 : 1)
{
}

void LongMapGate::reset()
{
  ring_next_ = 0;
  ring_size_ = 0;
  overlap_.clear();
}

void LongMapGate::noteFlush(TimeNs t)
{
  reset();
  has_flush_ = true;
  cooldown_until_ = t + fromSec(lc_.flush_cooldown);
}

bool LongMapGate::suspended(const CarveStats & c) const
{
  return c.rays >= 50 &&
         static_cast<double>(c.conflict_rays) > lc_.scene_conflict_ratio * static_cast<double>(c.rays);
}

bool LongMapGate::submapFails(const Submap & s, double kernel_c) const
{
  if (s.n < lc_.submap_min_corr) {return false;}
  const double n = static_cast<double>(s.n);
  const double mean = s.sum_r / n;
  const double var = std::max(0.0, s.sum_r2 / n - mean * mean);
  const double se = std::sqrt(var / n);
  const bool biased = std::abs(mean) > std::max(lc_.bias_min, lc_.bias_sigma * se);
  const bool few = static_cast<double>(s.inl) < lc_.submap_inlier_min * n;
  (void)kernel_c;
  return biased || few;
}

LongDecision LongMapGate::decide(const LongAlignResult & l, const Registration & reg,
  LongMap & lm, const SE3 & T_r, const Mat6 & cov_r, const DegeneracyInfo & deg_r, double tau,
  bool has_pred, const SE3 & T_pred)
{
  LongDecision d;
  // H2: sharp drop of the long-map overlap against its running median (scene change)
  const double ratio = l.num_points ? static_cast<double>(l.long_overlap) / l.num_points : 0.0;
  if (overlap_.size() >= 10 && ratio < lc_.scene_overlap_drop * overlap_.median()) {
    overlap_.push(ratio);
    d.status = LongStatus::SUSPENDED;
    return d;
  }
  overlap_.push(ratio);
  if (!l.numerical_ok) {
    d.status = LongStatus::NOT_CONVERGED;
    return d;
  }
  if (l.num_points == 0 ||
    static_cast<double>(l.num_inliers) < lc_.inlier_min * static_cast<double>(l.num_points))
  {
    d.status = LongStatus::LOW_INLIERS;
    return d;
  }
  // E4: per-submap residual statistics of the long correspondences at T_l
  const double kernel_c = std::max(1e-3, cfg_.kernel.scale_ratio * tau);
  for (auto & s : lm.submaps()) {s.n = 0; s.inl = 0; s.sum_r = 0.0; s.sum_r2 = 0.0;}
  double sum_extra = 0.0, sum_var_r = 0.0;
  int n_long = 0;
  for (const auto & f : reg.longFactors()) {
    if (f.kind != LongGicpFactor::LONG) {continue;}
    Submap & s = lm.submapOf(f.submap);
    ++s.n;
    s.sum_r += f.signed_pd;
    s.sum_r2 += f.signed_pd * f.signed_pd;
    if (std::abs(f.signed_pd) < kernel_c) {++s.inl;}
    sum_extra += f.extra_var;
    sum_var_r += s.var_r;
    ++n_long;
  }
  for (auto & s : lm.submaps()) {
    if (!s.valid || s.n == 0) {continue;}
    if (submapFails(s, kernel_c)) {
      ++s.failed;
      s.blacklist_left = lc_.blacklist_scans;
      s.probation = true;
      s.passes = 0;
      if (d.failed_submap < 0) {d.failed_submap = static_cast<int>(s.id);}
    } else {
      ++s.used;
    }
  }
  d.delta_raw = logRT(T_r.inverse() * l.T);
  // (E4 runs before G2: a corrupted submap often also stops the solver from converging, and it
  // must be isolated either way, not retried every scan)
  if (d.failed_submap >= 0) {
    d.status = LongStatus::SUBMAP;
    return d;
  }
  // A long result that disagrees with T_r (no convergence, motion prior, chi^2) blacklists the
  // submaps it relied on; probation re-checks them at the accepted pose (honest ones return).
  auto blacklistContributors = [&]() {
      for (auto & s : lm.submaps()) {
        if (!s.valid || s.n < lc_.submap_min_corr || s.probation) {continue;}
        ++s.failed;
        s.blacklist_left = lc_.blacklist_scans;
        s.probation = true;
        s.passes = 0;
        if (d.failed_submap < 0) {d.failed_submap = static_cast<int>(s.id);}
      }
    };
  // G2
  if (!l.converged || l.blowup) {
    d.status = LongStatus::NOT_CONVERGED;
    blacklistContributors();
    return d;
  }
  // F1: the long map may not move the estimate along directions degenerate for either problem
  Vec6 p = removeDegenerate(d.delta_raw, deg_r);
  p = removeDegenerate(p, l.degeneracy);
  p = removeDegenerate(p, deg_r);
  // G3: LiDAR-only constant-velocity prior (STRIDE's own past outputs)
  if (has_pred) {
    auto bad = [&](const SE3 & T) {
        const SE3 e = T_pred.inverse() * T;
        return e.translation().norm() > lc_.cv_gate_trans ||
               angleOf(e) > lc_.cv_gate_rot_deg * kDegToRad;
      };
    if (bad(l.T) && !bad(T_r)) {
      d.status = LongStatus::MOTION_PRIOR;
      blacklistContributors();
      return d;
    }
  }
  // E3: chi^2 of the projected disagreement against Σ_r + Σ_l + expected drift
  const double dof = std::max(1, l.num_inliers - 6);
  const Mat6 cov_l = registrationCovariance(l.H, l.degeneracy, l.sum_weighted_maha / dof, cfg_);
  Mat6 cov_d = Mat6::Zero();
  if (n_long > 0 && l.num_inliers > 0) {
    const double share = static_cast<double>(n_long) / static_cast<double>(l.num_inliers);
    cov_d.topLeftCorner<3, 3>() = share * (sum_var_r / n_long) * Mat3::Identity();
    cov_d.bottomRightCorner<3, 3>() = share * (sum_extra / n_long) * Mat3::Identity();
  }
  const Mat6 S = cov_r + cov_l + cov_d;
  const Eigen::LDLT<Mat6> ldlt(S);
  d.chi2 = ldlt.info() == Eigen::Success ? p.dot(ldlt.solve(p)) : 1e18;
  if (!std::isfinite(d.chi2) || d.chi2 > lc_.chi2) {
    d.status = LongStatus::CHI2;
    blacklistContributors();
    return d;
  }
  // G4: rate clamp (drift is removed gradually; bounds the per-step error)
  const double rn = p.head<3>().norm();
  const double tn = p.tail<3>().norm();
  double s = 1.0;
  const double rn_g = lc_.gain * rn, tn_g = lc_.gain * tn;
  const double max_r = lc_.max_corr_rot_deg * kDegToRad;
  if (rn_g > max_r) {s = std::min(s, max_r / rn_g);}
  if (tn_g > lc_.max_corr_trans) {s = std::min(s, lc_.max_corr_trans / tn_g);}
  d.delta_applied = (s * lc_.gain) * p;
  d.status = LongStatus::USED;
  return d;
}

bool LongMapGate::watchdog(const LongDecision & d, const SO3 & R)
{
  const bool failed = d.status == LongStatus::NOT_CONVERGED ||
    d.status == LongStatus::LOW_INLIERS || d.status == LongStatus::SUBMAP ||
    d.status == LongStatus::MOTION_PRIOR || d.status == LongStatus::CHI2;
  ring_[ring_next_] = Entry{failed, R * Vec3(d.delta_applied.tail<3>()),
    R * Vec3(d.delta_applied.head<3>())};
  ring_next_ = (ring_next_ + 1) % ring_.size();
  ring_size_ = std::min(ring_size_ + 1, ring_.size());
  Vec3 st = Vec3::Zero(), sr = Vec3::Zero();
  int fails = 0;
  for (std::size_t i = 0; i < ring_size_; ++i) {
    st += ring_[i].t;
    sr += ring_[i].r;
    if (ring_[i].failed) {++fails;}
  }
  const bool too_far = st.norm() > lc_.watchdog_trans ||
    sr.norm() > lc_.watchdog_rot_deg * kDegToRad;
  const bool too_many = static_cast<int>(ring_size_) >= lc_.watchdog_min_attempts &&
    static_cast<double>(fails) >= lc_.watchdog_fail_ratio * static_cast<double>(ring_size_);
  return too_far || too_many;
}

void LongMapGate::evaluateProbation(const Registration & reg, LongMap & lm, const SE3 & T,
  double tau)
{
  bool any = false;
  for (auto & s : lm.submaps()) {
    if (s.valid && s.probation && s.blacklist_left == 0) {
      any = true;
      s.n = 0; s.inl = 0; s.sum_r = 0.0; s.sum_r2 = 0.0;
    }
  }
  if (!any) {return;}
  const TwoTierTarget & tgt = reg.longTarget();
  const StridedCloud & src = reg.longSource();
  if (tgt.longmap != &lm || src.cloud == nullptr) {return;}
  const double kernel_c = std::max(1e-3, cfg_.kernel.scale_ratio * tau);
  const Eigen::Isometry3d Ti = toIsometry(T);
  const auto & factors = reg.longFactors();
  for (std::size_t i = 0; i < factors.size(); ++i) {
    if (factors[i].kind == LongGicpFactor::RECENT) {continue;}
    const std::size_t si = src.index(i);
    const Vec4 p4 = Ti * src.cloud->points[si];
    double d2 = 0.0;
    const std::int64_t idx = tgt.nearestLong(p4, d2, true);
    if (idx < 0 || d2 > tgt.gate2) {continue;}
    const LongVoxel & v = lm.voxels().voxels[static_cast<std::size_t>(idx)];
    Submap & s = lm.submapOf(v.submap);
    if (!s.probation || s.blacklist_left != 0) {continue;}
    const Vec3 n_src = Ti.linear() * src.cloud->normals[si];
    const Vec3 n = v.normalConsistency() >= cfg_.gicp.normal_consistency_min ? v.normal() : n_src;
    const double r = n.dot(v.mean() - p4.head<3>());
    ++s.n;
    s.sum_r += r;
    s.sum_r2 += r * r;
    if (std::abs(r) < kernel_c) {++s.inl;}
  }
  for (auto & s : lm.submaps()) {
    if (!(s.valid && s.probation && s.blacklist_left == 0) || s.n < lc_.submap_min_corr) {continue;}
    if (submapFails(s, kernel_c)) {
      ++s.failed;
      s.blacklist_left = lc_.blacklist_scans;
      s.passes = 0;
    } else if (++s.passes >= lc_.readmit_passes) {
      s.probation = false;
      s.passes = 0;
    }
  }
}

}  // namespace stride
