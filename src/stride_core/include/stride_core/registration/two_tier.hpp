// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Two-tier registration target for the long map (docs/long_map.md, DECISIONS I53).
// Association (long_map.association): recent_first (long voxels only where the recent fine map has
// no neighbour within the gate), nearest (closest voxel mean of either tier) or long_first (a
// usable long voxel wins, like a persistent map). Long voxels carry their age-aware extra
// variance. Whatever the association, the gate compares the result with the recent-only T_r.
// Same residual, Jacobian and Geman-McClure weighting as GicpFactor (gicp_factor.hpp).
#pragma once

#include <cstdint>
#include <limits>

#include "stride_core/map/local_map.hpp"
#include "stride_core/map/long_map.hpp"
#include "stride_core/registration/gicp_factor.hpp"
#include "stride_core/types/points.hpp"

namespace stride {

/// Every `stride`-th point of a cloud, as a source for the reduction (no copy).
struct StridedCloud
{
  const Cloud * cloud{nullptr};
  std::size_t stride{1};
  std::size_t index(std::size_t i) const {return i * stride;}
};

/// Recent fine map + long map, queried recent-first.
struct TwoTierTarget
{
  const VoxelMap * recent{nullptr};
  const LongMap * longmap{nullptr};
  double gate2{0.0};
  Vec3 position{Vec3::Zero()};
  int association{2};             ///< Config::LongMap::association
  double drift_weight{1.0};       ///< Config::LongMap::drift_weight
  /// Readmission evaluation: also match voxels of submaps on probation.
  bool include_probation{false};

  /// Nearest usable long voxel around p (7 cells), or -1.
  std::int64_t nearestLong(const Vec4 & p, double & d2, bool eval) const
  {
    const LongVoxelMap & m = longmap->voxels();
    const Eigen::Vector3i c = m.coord_of(p);
    static const int kOff[7][3] = {{0, 0, 0}, {1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0},
      {0, 0, 1}, {0, 0, -1}};
    std::int64_t best = -1;
    d2 = std::numeric_limits<double>::infinity();
    for (const auto & o : kOff) {
      const std::int64_t idx = m.find(c + Eigen::Vector3i(o[0], o[1], o[2]));
      if (idx < 0) {continue;}
      const auto i = static_cast<std::size_t>(idx);
      const bool ok = eval ? longmap->evaluable(i) : longmap->usable(i);
      if (!ok) {continue;}
      const double d = (m.voxels[i].mean() - p.head<3>()).squaredNorm();
      if (d < d2) {d2 = d; best = idx;}
    }
    return best;
  }
};

struct LongGicpFactor
{
  static constexpr std::size_t kInvalid = std::numeric_limits<std::size_t>::max();
  enum Kind : std::uint8_t { NONE = 0, RECENT = 1, LONG = 2 };

  struct Setting
  {
    const FactorParams * params{nullptr};
  };

  LongGicpFactor() = default;
  explicit LongGicpFactor(const Setting & s) : params(s.params) {}

  template<typename Voxel>
  static bool farSide(const Voxel & v, const Vec3 & n_src, const FactorParams & p)
  {
    return v.normalConsistency() >= p.min_consistency && n_src.squaredNorm() > 0.5 &&
           v.normal().dot(n_src) < p.min_cos;
  }

  template<typename Unused, typename Rejector>
  bool linearize(
    const TwoTierTarget & target, const StridedCloud & src, const Unused &,
    const Eigen::Isometry3d & T, std::size_t i, const Rejector &,
    Eigen::Matrix<double, 6, 6> * H, Eigen::Matrix<double, 6, 1> * b, double * e)
  {
    const Cloud & cloud = *src.cloud;
    const std::size_t si = src.index(i);
    const Vec4 & ps4 = cloud.points[si];
    const Vec4 p4 = T * ps4;
    const Mat3 R = T.linear();
    const Vec3 n_src = R * cloud.normals[si];
    if (!params->reuse) {
      kind = NONE;
      target_index = kInvalid;
      orientation_rejected = false;
      weight = 0.0;
      std::size_t k = 0;
      double d2r = 0.0, d2l = 0.0;
      const bool has_r = target.recent->nearest_neighbor_search(p4, &k, &d2r) && d2r <= target.gate2;
      bool has_l = false;
      std::int64_t idx = -1;
      if (target.association != 0 || !has_r) {
        idx = target.nearestLong(p4, d2l, false);
        has_l = idx >= 0 && d2l <= target.gate2;
      }
      bool use_long = false;
      if (target.association == 0) {use_long = !has_r && has_l;}
      else if (target.association == 1) {use_long = has_l && (!has_r || d2l < d2r);}
      else {use_long = has_l;}
      if (use_long) {
        const LongVoxel & v = target.longmap->voxels().voxels[static_cast<std::size_t>(idx)];
        if (farSide(v, n_src, *params)) {orientation_rejected = true; return false;}
        kind = LONG;
        target_index = static_cast<std::size_t>(idx);
        submap = v.submap;
        extra_var = target.longmap->extraVariance(target_index, target.position);
      } else if (has_r) {
        const MapVoxel & v = target.recent->voxels[target.recent->voxel_id(k)];
        if (farSide(v, n_src, *params)) {orientation_rejected = true; return false;}
        kind = RECENT;
        target_index = target.recent->voxel_id(k);
      } else {
        return false;
      }
    } else if (kind == NONE) {
      return false;
    }
    Vec3 mean, nrm;
    Mat3 vcov;
    double consistency;
    if (kind == RECENT) {
      const MapVoxel & v = target.recent->voxels[target_index];
      mean = v.mean(); vcov = v.cov(); nrm = v.normal(); consistency = v.normalConsistency();
    } else {
      const LongVoxel & v = target.longmap->voxels().voxels[target_index];
      mean = v.mean(); vcov = v.cov() + (target.drift_weight * extra_var) * Mat3::Identity(); nrm = v.normal();
      consistency = v.normalConsistency();
    }
    const Vec3 n_ref = consistency >= params->min_consistency ? nrm : n_src;
    const Vec3 ps = ps4.head<3>();
    const Vec3 r = mean - p4.head<3>();
    const Mat3 C = vcov + R * cloud.covs[si] * R.transpose();
    const Mat3 W = C.inverse();
    signed_pd = n_ref.dot(r);
    const double pd = std::abs(signed_pd);
    const double c2 = params->kernel_c * params->kernel_c;
    const double den = c2 + pd * pd;
    const double w = (c2 * c2) / (den * den);
    Eigen::Matrix<double, 3, 6> J;
    J.block<3, 3>(0, 0) = R * skew(ps);
    J.block<3, 3>(0, 3) = -R;
    const Eigen::Matrix<double, 6, 3> JtW = J.transpose() * W;
    *H = w * (JtW * J);
    *b = w * (JtW * r);
    jp = (n_ref.transpose() * J).transpose();
    maha2 = r.dot(W * r);
    *e = 0.5 * w * maha2;
    weight = w;
    return true;
  }

  template<typename A, typename B>
  double error(const A &, const B &, const Eigen::Isometry3d &) const {return 0.5 * weight * maha2;}

  bool inlier() const {return kind != NONE;}

  const FactorParams * params{nullptr};
  Kind kind{NONE};
  std::size_t target_index{kInvalid};
  std::uint32_t submap{0};
  double extra_var{0.0};
  bool orientation_rejected{false};
  double weight{0.0};
  double maha2{0.0};
  double signed_pd{0.0};
  Eigen::Matrix<double, 6, 1> jp{Eigen::Matrix<double, 6, 1>::Zero()};
};

}  // namespace stride
