// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// S4: per-point covariances (docs/DESIGN.md S4). kNN (k = 10) once on the deskewed registration
// cloud with small_gicp's KdTree rebuilt in place (patch 0003, serial builder = deterministic
// layout). Each covariance is regularised to a plane: eigenvalues (1, 1, plane_eps), or with
// knn.adaptive_gain > 0 (1, 1, clamp(gain * l0/l1, plane_eps, adaptive_max)) (I62). The normal
// (smallest eigenvector) is oriented toward the sensor origin, which is where the deskewed cloud
// is expressed. The covariances and normals stay with the points and are reused by the map.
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
  void compute(Cloud & cloud);

private:
  int k_;
  double eps_;
  double gain_;                 ///< knn.adaptive_gain (0 = fixed eps_)
  double eps_max_;
  int threads_;
  small_gicp::UnsafeKdTree<Cloud> tree_;
};

}  // namespace stride
