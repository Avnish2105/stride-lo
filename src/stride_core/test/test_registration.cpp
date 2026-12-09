// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Coarse-to-fine GICP recovers a known motion against a Gaussian voxel map.
#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>

#include "stride_core/map/local_map.hpp"
#include "stride_core/registration/point_covariance.hpp"
#include "stride_core/registration/registration.hpp"
#include "test_common.hpp"

using namespace stride;

TEST(Registration, RecoversKnownMotionInARoom)
{
  Config cfg;
  cfg.limits.map_fine_capacity = 100000;
  cfg.limits.map_coarse_capacity = 20000;
  std::mt19937_64 rng(8);
  const auto world = test::roomPoints(10, 7, 3, 0.08, rng, 0.005);
  // map built from the world seen at the identity pose
  Cloud map_cloud(world.size());
  for (const auto & p : world) {map_cloud.push(p, 0.0);}
  PointCovariance pc_map(cfg, map_cloud);
  pc_map.compute(map_cloud);
  LocalMap map(cfg);
  map.reset(0.3);
  map.insert(map_cloud, SE3(), 0);
  // scan: the same world from a moved sensor, sparser
  Vec6 xi;
  xi << 0.01, -0.02, 0.05, 0.15, -0.08, 0.03;
  const SE3 T_true = expRT(xi);
  Cloud scan(world.size());
  for (std::size_t i = 0; i < world.size(); i += 3) {scan.push(T_true.inverse() * world[i], 0.0);}
  PointCovariance pc_scan(cfg, scan);
  pc_scan.compute(scan);
  Registration reg(cfg, scan.capacity());
  const AlignResult a = reg.align(map, scan, SE3(), 0.3, 3.0, cfg.gate.max, cfg.gicp.coarse_iters);
  ASSERT_TRUE(a.converged);
  EXPECT_EQ(a.degeneracy.num_degenerate, 0);
  const SE3 err = T_true.inverse() * a.T;
  EXPECT_LT(err.translation().norm(), 0.005);
  EXPECT_LT(angleOf(err) * kRadToDeg, 0.05);
  EXPECT_GT(static_cast<double>(a.num_inliers) / a.num_points, 0.8);
}

TEST(PointCovariance, AdaptiveEpsKeepsPlanesStiffAndRoundsBlobs)
{
  // a crisp plane (z = 0, 2 mm noise) and a 3-D blob (random points in a 0.3 m cube)
  std::mt19937_64 rng(3);
  std::uniform_real_distribution<double> u(-0.15, 0.15);
  std::normal_distribution<double> nz(0.0, 0.002);
  Cloud cloud(400);
  for (int i = 0; i < 200; ++i) {cloud.push(Vec3(5.0 + 2.0 * u(rng), 2.0 * u(rng), nz(rng)), 0.0);}
  for (int i = 0; i < 200; ++i) {cloud.push(Vec3(-5.0 + u(rng), u(rng), 2.0 + u(rng)), 0.0);}
  auto normalEig = [](const Cloud & c, int i) {
      Eigen::SelfAdjointEigenSolver<Mat3> es(c.covs[i]);
      return es.eigenvalues()(0);
    };
  Config cfg;
  cfg.knn.adaptive_gain = 0.0;        // off: fixed plane_eps everywhere
  {
    PointCovariance pc(cfg, cloud);
    pc.compute(cloud);
    EXPECT_NEAR(normalEig(cloud, 10), 1e-3, 1e-9);
    EXPECT_NEAR(normalEig(cloud, 300), 1e-3, 1e-9);
  }
  cfg.knn.adaptive_gain = 10.0;
  cfg.knn.adaptive_max = 1.0;
  PointCovariance pc(cfg, cloud);
  pc.compute(cloud);
  // k = 10 neighbourhoods are small and elongated, so even a crisp plane has l0/l1 of ~0.01:
  // the plane stays an order of magnitude stiffer than the blob, which gets no fake normal
  EXPECT_LT(normalEig(cloud, 10), 0.1);
  EXPECT_GT(normalEig(cloud, 300), 0.5);
  EXPECT_LT(10.0 * normalEig(cloud, 10), normalEig(cloud, 300) + 0.5);
  EXPECT_LE(normalEig(cloud, 300), 1.0 + 1e-9);
}
