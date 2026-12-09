// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_factor: the SE(3) maps, the message contract and the EKF twist, checked numerically.
// The cross-check against GTSAM's BetweenFactor<Pose3> is in stride_gtsam/test/test_adapter.cpp.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

#include <stride_msgs/msg/lo_factor.hpp>

#include "stride_factor/chain_tracker.hpp"
#include "stride_factor/factor.hpp"

#include <unsupported/Eigen/AutoDiff>   // after Eigen/Core

namespace sf = stride_factor;
using sf::Mat6;
using sf::Vec6;

namespace {

Vec6 randomVec(std::mt19937 & rng, double rot, double trans)
{
  std::normal_distribution<double> n(0.0, 1.0);
  Vec6 xi;
  xi << rot * n(rng), rot * n(rng), rot * n(rng), trans * n(rng), trans * n(rng), trans * n(rng);
  return xi;
}

Mat6 randomCovariance(std::mt19937 & rng)
{
  std::normal_distribution<double> n(0.0, 1.0);
  Mat6 A;
  for (int r = 0; r < 6; ++r) {for (int c = 0; c < 6; ++c) {A(r, c) = n(rng);}}
  Mat6 H = A * A.transpose() + Mat6::Identity() * 0.5;
  H.topLeftCorner<3, 3>() *= 400.0;
  return H.inverse() * 1e-2;
}

stride_msgs::msg::LoFactor makeMsg(const Eigen::Isometry3d & T, const Mat6 & C,
  std::uint64_t chain = 1, std::int64_t ti = 1000000000, std::int64_t tj = 1100000000)
{
  stride_msgs::msg::LoFactor m;
  m.stamp_i.sec = static_cast<std::int32_t>(ti / 1000000000);
  m.stamp_i.nanosec = static_cast<std::uint32_t>(ti % 1000000000);
  m.stamp_j.sec = static_cast<std::int32_t>(tj / 1000000000);
  m.stamp_j.nanosec = static_cast<std::uint32_t>(tj % 1000000000);
  m.chain_id = chain;
  const Eigen::Quaterniond q(T.linear());
  m.t_ij.position.x = T.translation().x();
  m.t_ij.position.y = T.translation().y();
  m.t_ij.position.z = T.translation().z();
  m.t_ij.orientation.w = q.w();
  m.t_ij.orientation.x = q.x();
  m.t_ij.orientation.y = q.y();
  m.t_ij.orientation.z = q.z();
  for (Eigen::Index r = 0; r < 6; ++r) {
    for (Eigen::Index c = 0; c < 6; ++c) {m.covariance[static_cast<std::size_t>(r * 6 + c)] = C(r, c);}
  }
  m.health = 1;
  m.flags = 128;
  return m;
}

bool near(const Eigen::Isometry3d & a, const Eigen::Isometry3d & b, double tol)
{
  return (a.matrix() - b.matrix()).cwiseAbs().maxCoeff() < tol;
}

}  // namespace

TEST(Se3, LogInvertsExp)
{
  std::mt19937 rng(1);
  for (double scale : {1e-9, 1e-5, 1e-2, 0.3, 1.0}) {
    for (int k = 0; k < 50; ++k) {
      Vec6 xi = randomVec(rng, scale, 3.0 * scale);
      if (xi.head<3>().norm() > 3.0) {xi.head<3>() *= 3.0 / xi.head<3>().norm();}   // below pi
      const Vec6 back = sf::log(sf::exp(xi));
      EXPECT_LT((back - xi).norm(), 1e-9 * std::max(1.0, xi.norm())) << xi.transpose();
    }
  }
}

TEST(Se3, AdjointMovesAPerturbationAcrossAPose)
{
  std::mt19937 rng(2);
  for (int k = 0; k < 20; ++k) {
    const Eigen::Isometry3d T = sf::exp(randomVec(rng, 1.0, 2.0));
    const Vec6 d = randomVec(rng, 0.2, 0.5);
    EXPECT_TRUE(near(T * sf::exp(d) * T.inverse(), sf::exp(sf::adjoint(T) * d), 1e-9));
  }
}

TEST(Se3, RightJacobianInverseLinearisesTheLog)
{
  std::mt19937 rng(3);
  for (int k = 0; k < 20; ++k) {
    const Vec6 x = randomVec(rng, 0.15, 0.3);   // one factor: up to ~0.5 rad, 1 m
    const Vec6 d = randomVec(rng, 1e-4, 1e-4);
    const Vec6 lhs = sf::log(sf::exp(x) * sf::exp(d)) - x;
    const Vec6 rhs = sf::rightJacobianInverse(x) * d;
    EXPECT_LT((lhs - rhs).norm(), 2e-4 * d.norm()) << "x " << x.transpose();
  }
}

TEST(Message, RoundTripAndRejections)
{
  std::mt19937 rng(4);
  const Eigen::Isometry3d T = sf::exp(randomVec(rng, 0.1, 0.3));
  const Mat6 C = randomCovariance(rng);
  sf::Factor f;
  ASSERT_TRUE(sf::fromMsg(makeMsg(T, C, 7), f));
  EXPECT_TRUE(near(f.pose(), T, 1e-12));
  EXPECT_TRUE(f.covariance.isApprox(C, 1e-15));
  EXPECT_EQ(f.chain_id, 7u);
  EXPECT_EQ(f.health, sf::DEGRADED);
  EXPECT_EQ(f.flags, 128u);
  EXPECT_NEAR(f.dt(), 0.1, 1e-12);

  auto m = makeMsg(T, C);
  m.t_ij.orientation.w *= 1.01;               // not a unit quaternion
  EXPECT_FALSE(sf::fromMsg(m, f));
  m = makeMsg(T, C);
  m.t_ij.position.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sf::fromMsg(m, f));
  m = makeMsg(T, C, 1, 1000, 1000);           // no time between i and j
  EXPECT_FALSE(sf::fromMsg(m, f));
  Mat6 bad = C;
  bad(2, 2) = -1e-6;                          // not positive definite
  EXPECT_FALSE(sf::fromMsg(makeMsg(T, bad), f));
  bad = C;
  bad(0, 4) += 1e-3;                          // not symmetric
  EXPECT_FALSE(sf::fromMsg(makeMsg(T, bad), f));
}

TEST(Factor, InFrameKeepsTheDistribution)
{
  // T_true = T Exp(d) in the base frame must equal T' Exp(d') in the body frame with
  // d' = Ad(B) d, and d' must have Sigma' = Ad Sigma Ad^T: the Mahalanobis distance is unchanged.
  std::mt19937 rng(5);
  sf::Factor f;
  ASSERT_TRUE(sf::fromMsg(makeMsg(sf::exp(randomVec(rng, 0.1, 0.3)), randomCovariance(rng)), f));
  const Eigen::Isometry3d B = sf::exp((Vec6() << 0.1, -1.9, 0.3, -0.35, 0.02, -0.07).finished());
  const sf::Factor g = sf::inFrame(f, B);
  ASSERT_TRUE(sf::isSpd(g.covariance));
  for (int k = 0; k < 10; ++k) {
    const Vec6 d = randomVec(rng, 0.01, 0.02);
    const Eigen::Isometry3d true_body = B * (f.pose() * sf::exp(d)) * B.inverse();
    const Vec6 d_body = sf::log(g.pose().inverse() * true_body);
    EXPECT_LT((d_body - sf::adjoint(B) * d).norm(), 1e-9);
    EXPECT_NEAR(d_body.dot(g.covariance.ldlt().solve(d_body)), d.dot(f.covariance.ldlt().solve(d)),
      1e-6 * d.dot(f.covariance.ldlt().solve(d)));
  }
}

TEST(LeastSquares, WhitenedErrorIsTheMahalanobisDistance)
{
  std::mt19937 rng(6);
  sf::Factor f;
  ASSERT_TRUE(sf::fromMsg(makeMsg(sf::exp(randomVec(rng, 0.1, 0.3)), randomCovariance(rng)), f));
  Mat6 S;
  ASSERT_TRUE(sf::sqrtInformation(f.covariance, S));
  EXPECT_TRUE((S * f.covariance * S.transpose()).isApprox(Mat6::Identity(), 1e-9));

  const Eigen::Isometry3d Ti = sf::exp(randomVec(rng, 1.0, 5.0));
  const Vec6 d = randomVec(rng, 0.01, 0.03);
  const Eigen::Isometry3d Tj = Ti * f.pose() * sf::exp(d);
  const Eigen::Quaterniond qi(Ti.linear()), qj(Tj.linear());
  const Vec6 e = sf::betweenError(qi, Eigen::Vector3d(Ti.translation()), qj,
      Eigen::Vector3d(Tj.translation()), f);
  EXPECT_LT((e - d).norm(), 1e-9);            // exactly the right perturbation
  EXPECT_NEAR((S * e).squaredNorm(), d.dot(f.covariance.ldlt().solve(d)), 1e-6);

  // The pose of j through the factor has zero error.
  const Eigen::Isometry3d Tj0 = Ti * f.pose();
  const Eigen::Quaterniond qj0(Tj0.linear());
  EXPECT_LT(sf::betweenError(qi, Eigen::Vector3d(Ti.translation()), qj0,
      Eigen::Vector3d(Tj0.translation()), f).norm(), 1e-12);
  EXPECT_FALSE(sf::sqrtInformation(-f.covariance, S));
}

TEST(LeastSquares, AutomaticDifferentiationMatchesFiniteDifferences)
{
  // A Ceres cost differentiates betweenError with Jets; Eigen's AutoDiffScalar is the same idea.
  // Derivative w.r.t. the translation of j and a rotation of j, at a nonzero and a zero error.
  using AD = Eigen::AutoDiffScalar<Eigen::Matrix<double, 6, 1>>;
  std::mt19937 rng(7);
  sf::Factor f;
  ASSERT_TRUE(sf::fromMsg(makeMsg(sf::exp(randomVec(rng, 0.1, 0.3)), randomCovariance(rng)), f));
  const Eigen::Isometry3d Ti = sf::exp(randomVec(rng, 1.0, 5.0));
  for (double err : {0.0, 0.02}) {
    const Eigen::Isometry3d Tj = Ti * f.pose() * sf::exp(randomVec(rng, err, err));
    const Eigen::Quaterniond qi(Ti.linear()), qj(Tj.linear());
    const Eigen::Vector3d ti = Ti.translation(), tj = Tj.translation();

    // parameters: [rotation vector applied on the right of q_j (3), t_j (3)]
    auto eval = [&](const Vec6 & p) {
        const Eigen::Quaterniond qp = qj * Eigen::Quaterniond(sf::exp(
          (Vec6() << p.head<3>(), 0, 0, 0).finished()).linear());
        return sf::betweenError(qi, ti, qp, Eigen::Vector3d(tj + p.tail<3>()), f);
      };
    Eigen::Matrix<double, 6, 6> J_num;
    const double h = 1e-6;
    for (int c = 0; c < 6; ++c) {
      Vec6 dp = Vec6::Zero();
      dp(c) = h;
      J_num.col(c) = (eval(dp) - eval(-dp)) / (2.0 * h);
    }

    // AD: q_j * [1, p/2] to first order is exact for derivatives at p = 0
    Eigen::Matrix<AD, 3, 1> rp, tp;
    for (int i = 0; i < 3; ++i) {
      rp(i) = AD(0.0, 6, i);
      tp(i) = AD(tj(i), 6, 3 + i);
    }
    const Eigen::Quaternion<AD> qj_ad(AD(qj.w()), AD(qj.x()), AD(qj.y()), AD(qj.z()));
    const Eigen::Quaternion<AD> dq(AD(1.0), rp(0) / 2.0, rp(1) / 2.0, rp(2) / 2.0);
    const Eigen::Quaternion<AD> qi_ad = qi.cast<AD>();
    const Eigen::Matrix<AD, 3, 1> ti_ad = ti.cast<AD>();
    const Eigen::Matrix<AD, 6, 1> e = sf::betweenError(qi_ad, ti_ad, Eigen::Quaternion<AD>(qj_ad * dq),
        tp, f);
    Eigen::Matrix<double, 6, 6> J_ad;
    for (int r = 0; r < 6; ++r) {
      ASSERT_TRUE(e(r).derivatives().allFinite()) << "err " << err;
      J_ad.row(r) = e(r).derivatives().transpose();
    }
    EXPECT_LT((J_ad - J_num).cwiseAbs().maxCoeff(), 1e-6) << "err " << err << "\nAD\n" << J_ad <<
      "\nnumeric\n" << J_num;
  }
}

TEST(Ekf, TwistOfAConstantBodyTwist)
{
  std::mt19937 rng(8);
  const Vec6 xi = (Vec6() << 0.3, -0.1, 0.8, 1.2, 0.1, -0.05).finished();   // rad/s, m/s
  const double dt = 0.1;
  const Mat6 C = randomCovariance(rng);
  sf::Factor f;
  ASSERT_TRUE(sf::fromMsg(makeMsg(sf::exp(dt * xi), C, 1, 2000000000, 2100000000), f));
  sf::Twist tw;
  ASSERT_TRUE(sf::toTwist(f, tw));
  EXPECT_LT((tw.xi - xi).norm(), 1e-9);
  // first-order propagation: a perturbation d of T_ij moves the twist by Jr^-1 d / dt
  const Vec6 d = randomVec(rng, 1e-5, 1e-5);
  sf::Factor g = f;
  const Eigen::Isometry3d Tp = f.pose() * sf::exp(d);
  g.q_ij = Eigen::Quaterniond(Tp.linear());
  g.t_ij = Tp.translation();
  sf::Twist tw2;
  ASSERT_TRUE(sf::toTwist(g, tw2));
  EXPECT_LT(((tw2.xi - tw.xi) - sf::rightJacobianInverse(dt * xi) * d / dt).norm(), 1e-3 * d.norm() / dt);
  EXPECT_TRUE(sf::isSpd(tw.covariance));
  // near zero motion the twist covariance is Sigma / dt^2
  ASSERT_TRUE(sf::fromMsg(makeMsg(Eigen::Isometry3d::Identity(), C, 1, 0, 50000000), f));
  ASSERT_TRUE(sf::toTwist(f, tw));
  EXPECT_TRUE(tw.covariance.isApprox(C / (0.05 * 0.05), 1e-12));
}

TEST(Ekf, RosOrderSwapsTheBlocks)
{
  Mat6 C = Mat6::Zero();
  C(0, 0) = 1;   // rx
  C(3, 3) = 2;   // tx
  C(0, 3) = C(3, 0) = 0.5;
  const Mat6 R = sf::toRosOrder(C);
  EXPECT_EQ(R(0, 0), 2);   // x
  EXPECT_EQ(R(3, 3), 1);   // roll
  EXPECT_EQ(R(0, 3), 0.5);
  EXPECT_TRUE(sf::toRosOrder(R).isApprox(C));
  const Vec6 v = (Vec6() << 1, 2, 3, 4, 5, 6).finished();
  EXPECT_EQ(sf::toRosOrder(v)(0), 4);
  EXPECT_EQ(sf::toRosOrder(v)(5), 3);
}

TEST(ChainTracker, ClassifiesFactors)
{
  using D = sf::ChainTracker::Decision;
  sf::ChainTracker t;
  const Mat6 C = Mat6::Identity() * 1e-4;
  const Eigen::Isometry3d I = Eigen::Isometry3d::Identity();
  EXPECT_EQ(t.observe(makeMsg(I, C, 5, 100, 200)), D::FIRST);
  EXPECT_EQ(t.observe(makeMsg(I, C, 5, 200, 300)), D::CONTINUE);
  EXPECT_EQ(t.observe(makeMsg(I, C, 5, 400, 500)), D::GAP);           // 300 -> 400 lost
  EXPECT_EQ(t.observe(makeMsg(I, C, 5, 400, 500)), D::OUT_OF_ORDER);  // duplicate
  EXPECT_EQ(t.observe(makeMsg(I, C, 9, 900, 1000)), D::NEW_CHAIN);
  EXPECT_EQ(t.observe(makeMsg(I, C, 5, 500, 600)), D::STALE);
  EXPECT_EQ(t.breaks(), 1u);
  EXPECT_EQ(t.chain(), 9u);
  EXPECT_FALSE(sf::ChainTracker::usable(D::STALE));
  EXPECT_TRUE(sf::ChainTracker::usable(D::GAP));
  EXPECT_STREQ(sf::toString(D::NEW_CHAIN), "new_chain");
}
