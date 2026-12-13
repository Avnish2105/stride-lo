// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Gyro bias and gravity from motion at a cold INIT (DECISIONS I76).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "stride_core/config/config.hpp"
#include "stride_core/deskew/bias_estimator.hpp"
#include "stride_core/deskew/imu_buffer.hpp"

using namespace stride;

namespace {

/// A trotting body: roll/pitch oscillation at the gait frequency plus a slow yaw turn.
Vec3 omegaAt(double t)
{
  return Vec3(0.25 * std::sin(2.0 * M_PI * 2.0 * t), 0.2 * std::cos(2.0 * M_PI * 2.0 * t + 0.4),
           0.3 + 0.1 * std::sin(0.7 * t));
}

struct Motion
{
  std::vector<SO3> R;   ///< body orientation at every 1 ms
  double h{0.001};
  explicit Motion(double T)
  {
    SO3 r;
    const int n = static_cast<int>(T / h) + 1;
    R.reserve(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
      R.push_back(r);
      r = r * SO3::exp(omegaAt((i + 0.5) * h) * h);
    }
  }
  const SO3 & at(double t) const {return R[static_cast<std::size_t>(std::lround(t / h))];}
};

struct MotionRun
{
  bool done{false};
  double t_done{0.0};
  Vec3 bias, up_true, up;
  bool gravity{false};
};

/// IMU at 200 Hz with a constant gyro bias; LO steps at 10 Hz whose poses carry independent
/// rotation noise (so step errors telescope), and optionally one untelescoped jump at t_jump.
MotionRun run(const Vec3 & b, double pose_noise_deg, double jump_deg, double t_jump)
{
  Config cfg;
  ImuBuffer imu(cfg);
  MotionBias mb(cfg);
  const double T = 6.0;
  const Motion m(T);
  const Vec3 g_world(0.0, 0.0, 9.81);
  for (double t = 0.0; t <= T; t += 0.005) {
    ImuSample s;
    s.t = fromSec(t);
    s.gyro = omegaAt(t) + b;
    // specific force: gravity seen in the body frame + a zero-mean gait bounce
    s.acc = m.at(t).inverse() * g_world + Vec3(0.0, 0.0, 1.5 * std::sin(2.0 * M_PI * 2.0 * t));
    imu.push(s);
  }
  std::mt19937_64 rng(7);
  std::normal_distribution<double> n(0.0, pose_noise_deg * M_PI / 180.0);
  auto noisy = [&](double t) {return m.at(t) * SO3::exp(Vec3(n(rng), n(rng), n(rng)));};
  MotionRun r;
  SO3 R_prev = noisy(0.1);
  for (double t = 0.2; t <= T - 0.1; t += 0.1) {
    SO3 R_now = noisy(t);
    SO3 dR = R_prev.inverse() * R_now;
    if (jump_deg > 0.0 && std::abs(t - t_jump) < 0.05) {
      dR = dR * SO3::exp(Vec3(0.0, 0.0, jump_deg * M_PI / 180.0));
    }
    if (mb.addStep(fromSec(t - 0.1), fromSec(t), dR, imu)) {
      r.done = true;
      r.t_done = t;
      r.bias = mb.bias();
      r.gravity = mb.hasGravity();
      r.up = mb.gravityUp();
      r.up_true = (m.at(t).inverse() * Vec3::UnitZ()).normalized();
      return r;
    }
    R_prev = R_now;
  }
  return r;
}

}  // namespace

TEST(MotionBias, RecoversBiasAndGravityWhileMoving)
{
  const Vec3 b(0.010, -0.006, 0.004);
  const MotionRun r = run(b, 0.03, 0.0, 0.0);
  ASSERT_TRUE(r.done);
  EXPECT_LE(r.t_done, 0.1 + 1.5 + 0.11);   // the first window completes
  EXPECT_LT((r.bias - b).norm(), 1e-3) << r.bias.transpose();
  ASSERT_TRUE(r.gravity);
  // the gait bounce averages out; tilt error well under a degree
  EXPECT_LT(std::acos(std::clamp(r.up.dot(r.up_true), -1.0, 1.0)) * 180.0 / M_PI, 1.0);
}

TEST(MotionBias, InconsistentWindowIsNotUsed)
{
  // a 0.5 deg LO rotation error in one step of the first window: its halves disagree
  // (0.5 deg over 0.75 s = 0.012 rad/s > tol), so that window is dropped and a later clean one used
  const Vec3 b(0.010, -0.006, 0.004);
  const MotionRun r = run(b, 0.03, 0.5, 0.5);
  ASSERT_TRUE(r.done);
  EXPECT_GT(r.t_done, 1.7);
  EXPECT_LT((r.bias - b).norm(), 1e-3) << r.bias.transpose();
}

TEST(MotionBias, FirstStandstillReplacesAMotionBias)
{
  // I79: after a moving INIT the first standstill window replaces the bias; later ones blend.
  Config cfg;
  ImuBuffer imu(cfg);
  BiasEstimator be(cfg);
  const Vec3 b_true(0.004, -0.003, 0.002);
  for (double t = 0.0; t <= 6.0; t += 0.005) {
    ImuSample s;
    s.t = fromSec(t);
    s.gyro = b_true;
    s.acc = Vec3(0.0, 0.0, 9.81);
    imu.push(s);
  }
  const Vec3 b_motion(0.010, 0.0, 0.0);   // an off motion estimate
  be.setFromMotion(b_motion, nullptr);
  auto standstill = [&](double from, double to) {
    for (double t = from; t + 0.1 <= to + 1e-9; t += 0.1) {
      be.update(true, fromSec(t), fromSec(t + 0.1), &imu, SE3());
    }
    be.closeWindow();
  };
  standstill(0.0, 1.1);   // one window (min_duration 1 s)
  EXPECT_LT((be.bias() - b_true).norm(), 1e-6) << "replaced, not blended with the motion bias";
  be.setBias(b_motion);   // a tracking-time bias: the next standstill blends (bias_alpha)
  standstill(2.0, 3.1);
  const Vec3 blended = (1.0 - cfg.standstill.bias_alpha) * b_motion + cfg.standstill.bias_alpha * b_true;
  EXPECT_LT((be.bias() - blended).norm(), 1e-6);
}
