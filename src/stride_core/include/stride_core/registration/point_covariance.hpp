// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// S4: per-point covariances (docs/DESIGN.md S4). kNN (k = 10) once on the deskewed registration
// cloud with small_gicp's KdTree rebuilt in place (patch 0003, serial builder = deterministic
// layout). Each covariance is regularised to a plane: eigenvalues (1, 1, plane_eps), or with
// knn.adaptive_gain > 0 (1, 1, clamp(gain * l0/l1, plane_eps, adaptive_max)) (I62). The normal
// (smallest eigenvector) is oriented toward the sensor origin, which is where the deskewed cloud
// is expressed. The covariances and normals stay with the points and are reused by the map.
// With knn.line_ratio > 0, points whose neighbourhood is a line (no normal) are removed from the
// cloud (in order, serially: deterministic) (I64).
#pragma once

#include "stride_core/config/config.hpp"
#include "stride_core/third_party/small_gicp_check.hpp"
#include "stride_core/types/points.hpp"

namespace stride {

class PointCovariance
{
public:
  /// `cloud` must outlive this object (the tree keeps a reference).
  PointCovariance(const Config & cfg, const Cloud & cloud);

  /// Rebuild the tree for the current cloud contents and fill cloud.covs / cloud.normals.
  /// Returns the number of line-neighbourhood points removed (0 unless knn.line_ratio > 0).
  std::size_t compute(Cloud & cloud);

private:
  int k_;
  double eps_;
  double gain_;                 ///< knn.adaptive_gain (0 = fixed eps_)
  double eps_max_;
  double line_ratio_;           ///< knn.line_ratio (0 = keep all)
  std::vector<std::uint8_t> drop_;   ///< per point, sized to the cloud capacity
  int threads_;
  small_gicp::UnsafeKdTree<Cloud> tree_;
};

}  // namespace stride
