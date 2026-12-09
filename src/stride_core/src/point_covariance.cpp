// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/registration/point_covariance.hpp"

#include <algorithm>

#include <Eigen/Eigenvalues>

#include "stride_core/util/parallel.hpp"

namespace stride {

PointCovariance::PointCovariance(const Config & cfg, const Cloud & cloud)
: k_(std::clamp(cfg.knn.k, 3, 64)),
  eps_(cfg.knn.plane_eps),
  gain_(cfg.knn.adaptive_gain),
  eps_max_(std::max(cfg.knn.adaptive_max, cfg.knn.plane_eps)),
  line_ratio_(cfg.knn.line_ratio),
  drop_(cloud.capacity(), 0),
  threads_(cfg.threads.num_threads),
  tree_(cloud, small_gicp::deferred_build)
{
  // KdTreeBuilder resizes indices and nodes to the cloud size (<= capacity, which comes from
  // limits.max_registration_points). Reserve both up front so rebuild() never grows them: sizing
  // them from whatever warm-up happened to see allocated on a later, larger scan (rule 5, I58).
  tree_.indices.reserve(cloud.capacity());
  tree_.nodes.reserve(cloud.capacity());
}

std::size_t PointCovariance::compute(Cloud & cloud)
{
  tree_.rebuild(small_gicp::KdTreeBuilder());
  const std::int64_t n = static_cast<std::int64_t>(cloud.size());
  const int k = std::min<int>(k_, static_cast<int>(n));
  if (k < 3) {
    for (std::int64_t i = 0; i < n; ++i) {
      cloud.covs[i].setIdentity();
      cloud.normals[i].setZero();
    }
    return 0;
  }
  parallelBlocks(n, threads_, [&](std::int64_t begin, std::int64_t end, int) {
      std::size_t idx[64];
      double d2[64];
      for (std::int64_t i = begin; i < end; ++i) {
        const std::size_t found = tree_.knn_search(cloud.points[i], k, idx, d2);
        Vec3 sum = Vec3::Zero();
        Mat3 sum_sq = Mat3::Zero();
        for (std::size_t j = 0; j < found; ++j) {
          const Vec3 q = cloud.points[idx[j]].head<3>();
          sum += q;
          sum_sq += q * q.transpose();
        }
        const double cnt = static_cast<double>(found > 0 ? found : 1);
        const Vec3 mean = sum / cnt;
        const Mat3 C = sum_sq / cnt - mean * mean.transpose();
        Eigen::SelfAdjointEigenSolver<Mat3> es;
        es.computeDirect(C);
        const Mat3 U = es.eigenvectors();   // ascending eigenvalues: column 0 = normal
        drop_[static_cast<std::size_t>(i)] =
          (line_ratio_ > 0.0 && es.eigenvalues()(1) < line_ratio_ * es.eigenvalues()(2)) ? 1 : 0;
        double eps = eps_;
        if (gain_ > 0.0) {
          // shape-adaptive (I62): how plane-like is this neighbourhood? l0/l1 ~ 0 for a crisp
          // plane, -> 1 for a blob or a line; only a plane earns a stiff normal
          const Vec3 & l = es.eigenvalues();
          const double r = l(1) > 1e-12 ? std::max(l(0), 0.0) / l(1) : 1.0;
          eps = std::clamp(gain_ * r, eps_, eps_max_);
        }
        const Vec3 diag(eps, 1.0, 1.0);
        cloud.covs[i] = U * diag.asDiagonal() * U.transpose();
        Vec3 nrm = U.col(0);
        if (nrm.dot(cloud.points[i].head<3>()) > 0.0) {nrm = -nrm;}   // face the sensor (origin)
        cloud.normals[i] = nrm;
      }
    });
  if (line_ratio_ <= 0.0) {return 0;}
  // remove line-neighbourhood points, keeping the order (serial: deterministic)
  std::size_t out = 0;
  for (std::size_t i = 0; i < static_cast<std::size_t>(n); ++i) {
    if (drop_[i]) {continue;}
    if (out != i) {
      cloud.points[out] = cloud.points[i];
      cloud.covs[out] = cloud.covs[i];
      cloud.normals[out] = cloud.normals[i];
      cloud.times[out] = cloud.times[i];
    }
    ++out;
  }
  const std::size_t removed = static_cast<std::size_t>(n) - out;
  cloud.resize(out);
  return removed;
}

}  // namespace stride
