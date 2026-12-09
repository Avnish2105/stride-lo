// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// LioBackend on a synthetic run: a known smooth 3-D trajectory (standstill, then a circle with a
// vertical sine and roll/pitch oscillations), a 200 Hz IMU synthesised from it (gravity, bias,
// white noise, the LiDAR<->IMU clock offset) and noisy relative-pose "LO" factors with known Sigma.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "stride_lio_example/lio_backend.hpp"

namespace {

constexpr double kG = 9.81;
constexpr std::int64_t kT0 = 1000LL * 1000000000LL;   // absolute start [ns]

struct SimConfig
{
  double duration = 60.0;
  gtsam::Pose3 imu_T_base;          // E
  double imu_time_offset = -0.0095;
  double lo_start = 0.5;            // first factor starts at the node at this time [s]
  double gap_from = -1.0, gap_to = -1.0;   // no factors ending in (from, to]; new chain after
  double sigma_rot = 3e-4, sigma_trans = 2e-3;   // LO noise per factor
  int bad_factor = -1;              // index of a factor sent with a non-SPD Sigma
  unsigned seed = 7;
};

/// Truth: base pose in the world (z up), t in seconds since start.
gtsam::Pose3 basePose(double t)
{
  // phase: standstill for 1 s, smooth (quintic) ramp to 0.2 rad/s over 2 s, constant after
  const double w = 0.2, Tr = 2.0;
  double phi = 0.0;
  if (t > 1.0 && t <= 3.0) {
    const double u = (t - 1.0) / Tr;
    phi = w * Tr * (std::pow(u, 6) - 3.0 * std::pow(u, 5) + 2.5 * std::pow(u, 4));
  } else if (t > 3.0) {
    phi = w * Tr * 0.5 + w * (t - 3.0);
  }
  const double R = 5.0, A = 0.3;
  const gtsam::Point3 p(R * std::cos(phi), R * std::sin(phi), A * std::sin(2.0 * phi));
  const double yaw = phi + M_PI / 2, roll = 0.05 + 0.1 * std::sin(1.3 * phi),
    pitch = -0.03 + 0.08 * std::sin(0.9 * phi);
  return gtsam::Pose3(gtsam::Rot3::Ypr(yaw, pitch, roll), p);
}

struct Result
{
  std::vector<stride_lio::NodeEstimate> causal, smoothed;
  stride_lio::Stats stats;
};

Result run(const stride_lio::Params & params, const SimConfig & c)
{
  const gtsam::Pose3 E = c.imu_T_base, Einv = E.inverse();
  auto imuPose = [&](double t) {return basePose(t) * Einv;};   // T_w_imu = T_w_base * base_T_imu
  std::mt19937 rng(c.seed);
  std::normal_distribution<double> n01(0.0, 1.0);
  const gtsam::Vector3 ba(0.02, -0.01, 0.015), bg(0.003, -0.002, 0.004);
  const double sa = 0.02, sg = 0.002;   // per-sample white noise

  stride_lio::LioBackend be(params, E);
  struct Pending {double due; stride_msgs::msg::LoFactor f;};
  std::vector<Pending> pending;
  std::vector<std::int64_t> node_ns;
  std::vector<double> node_t;
  const std::int64_t off = static_cast<std::int64_t>(std::llround(c.imu_time_offset * 1e9));
  int chain = 1, nfac = 0;
  bool in_gap = false;
  const int steps = static_cast<int>(c.duration * 200.0);
  for (int m = 0; m <= steps; ++m) {
    const double tau = m * 0.005;                      // true time (LiDAR clock), s since start
    const std::int64_t raw = kT0 + m * 5000000LL - off;   // IMU stamp
    // ---- IMU sample at tau
    const double h = 1e-4, h2 = 1e-3;
    const gtsam::Rot3 Rm = imuPose(tau - h).rotation(), Rp = imuPose(tau + h).rotation();
    const gtsam::Vector3 omega = gtsam::Rot3::Logmap(Rm.between(Rp)) / (2.0 * h);
    const gtsam::Vector3 acc_w = (imuPose(tau + h2).translation() - 2.0 * imuPose(tau).translation() +
      imuPose(tau - h2).translation()) / (h2 * h2);
    const gtsam::Vector3 f = imuPose(tau).rotation().unrotate(acc_w - gtsam::Vector3(0, 0, -kG));
    be.addImu(raw, f + ba + sa * gtsam::Vector3(n01(rng), n01(rng), n01(rng)),
      omega + bg + sg * gtsam::Vector3(n01(rng), n01(rng), n01(rng)));
    // ---- node every 0.1 s on an IMU stamp (node time = raw stamp, in the LiDAR clock)
    if (m % 20 == 0) {
      be.addNodeRequest(raw);
      node_ns.push_back(raw);
      node_t.push_back(static_cast<double>(raw - kT0) * 1e-9);
      const std::size_t k = node_t.size() - 1;
      // LO factor k-1 -> k, available 0.1 s later
      if (k >= 1 && node_t[k - 1] >= c.lo_start - 1e-6) {
        const bool gap = node_t[k] > c.gap_from && node_t[k] <= c.gap_to;
        if (gap) {
          in_gap = true;
        } else if (!(in_gap && node_t[k - 1] <= c.gap_to)) {   // after a gap: start at a node past it
          if (in_gap) {in_gap = false; ++chain;}
          const gtsam::Pose3 Tij = basePose(node_t[k - 1]).between(basePose(node_t[k]));
          gtsam::Vector6 xi;
          for (int d = 0; d < 6; ++d) {xi(d) = n01(rng) * (d < 3 ? c.sigma_rot : c.sigma_trans);}
          const gtsam::Pose3 meas = Tij * gtsam::Pose3::Expmap(xi);
          stride_msgs::msg::LoFactor lf;
          lf.stamp_i.sec = static_cast<std::int32_t>(node_ns[k - 1] / 1000000000LL);
          lf.stamp_i.nanosec = static_cast<std::uint32_t>(node_ns[k - 1] % 1000000000LL);
          lf.stamp_j.sec = static_cast<std::int32_t>(node_ns[k] / 1000000000LL);
          lf.stamp_j.nanosec = static_cast<std::uint32_t>(node_ns[k] % 1000000000LL);
          lf.chain_id = static_cast<std::uint64_t>(chain);
          lf.t_ij.position.x = meas.x();
          lf.t_ij.position.y = meas.y();
          lf.t_ij.position.z = meas.z();
          const gtsam::Quaternion q = meas.rotation().toQuaternion();
          lf.t_ij.orientation.w = q.w();
          lf.t_ij.orientation.x = q.x();
          lf.t_ij.orientation.y = q.y();
          lf.t_ij.orientation.z = q.z();
          for (int d = 0; d < 6; ++d) {
            const double s = d < 3 ? c.sigma_rot : c.sigma_trans;
            lf.covariance[static_cast<std::size_t>(d) * 7] = (nfac == c.bad_factor) ? -1.0 : s * s;
          }
          lf.health = stride_msgs::msg::LoFactor::HEALTH_OK;
          pending.push_back({node_t[k] + 0.1, lf});
          ++nfac;
        }
      }
    }
    while (!pending.empty() && pending.front().due <= tau + 1e-9) {
      be.addLoFactor(pending.front().f);
      pending.erase(pending.begin());
    }
  }
  for (const auto & p : pending) {be.addLoFactor(p.f);}
  be.finish();
  return {be.takeCausal(), be.takeSmoothed(), be.stats()};
}

struct Errors
{
  double max_trans{0}, max_tilt{0}, rms_trans{0};
  std::vector<double> t, trans;
};

/// Errors of the base trajectory after a yaw + translation alignment at the first estimate.
Errors errors(const std::vector<stride_lio::NodeEstimate> & v, const gtsam::Pose3 & E)
{
  Errors e;
  if (v.empty()) {return e;}
  auto tsec = [](std::int64_t t) {return static_cast<double>(t - kT0) * 1e-9;};
  const gtsam::Pose3 est0 = v.front().T_w_imu * E, tru0 = basePose(tsec(v.front().t_ns));
  const gtsam::Matrix3 Rd = tru0.rotation().matrix() * est0.rotation().matrix().transpose();
  const gtsam::Rot3 Rz = gtsam::Rot3::Yaw(std::atan2(Rd(1, 0), Rd(0, 0)));
  const gtsam::Pose3 A(Rz, tru0.translation() - Rz.rotate(est0.translation()));
  double ss = 0;
  for (const auto & n : v) {
    const gtsam::Pose3 est = A * (n.T_w_imu * E), tru = basePose(tsec(n.t_ns));
    const double dt = (est.translation() - tru.translation()).norm();
    const gtsam::Vector3 ge = est.rotation().unrotate(gtsam::Vector3::UnitZ());
    const gtsam::Vector3 gt = tru.rotation().unrotate(gtsam::Vector3::UnitZ());
    const double tilt = std::acos(std::clamp(ge.dot(gt), -1.0, 1.0));
    e.max_trans = std::max(e.max_trans, dt);
    e.max_tilt = std::max(e.max_tilt, tilt);
    ss += dt * dt;
    e.t.push_back(tsec(n.t_ns));
    e.trans.push_back(dt);
  }
  e.rms_trans = std::sqrt(ss / static_cast<double>(v.size()));
  return e;
}

stride_lio::Params testParams()
{
  stride_lio::Params p;
  p.acc_noise = 0.05;
  p.gyro_noise = 0.005;
  p.acc_bias_rw = 1e-3;
  p.gyro_bias_rw = 1e-4;
  return p;
}

TEST(LioBackend, TracksSyntheticTrajectory)
{
  const SimConfig c;
  const Result r = run(testParams(), c);
  const Errors ec = errors(r.causal, c.imu_T_base), es = errors(r.smoothed, c.imu_T_base);
  std::printf("causal: max %.3f m rms %.3f m tilt %.4f rad | smoothed: max %.3f m rms %.3f m tilt %.4f rad | "
    "%zu causal, %llu IMU-only, %llu restarts\n", ec.max_trans, ec.rms_trans, ec.max_tilt, es.max_trans,
    es.rms_trans, es.max_tilt, r.causal.size(), static_cast<unsigned long long>(r.stats.causal_imu_only),
    static_cast<unsigned long long>(r.stats.restarts));
  EXPECT_GT(r.causal.size(), 580u);
  EXPECT_EQ(r.causal.size(), r.smoothed.size());
  EXPECT_EQ(r.stats.restarts, 0u);
  // the last factor ends at a node the IMU never covers (end of data): unmatched
  EXPECT_LE(r.stats.lo_drop_unmatched, 1u);
  EXPECT_EQ(r.stats.lo_used + r.stats.lo_drop_unmatched, r.stats.lo_received);
  EXPECT_LT(ec.max_trans, 0.15);
  EXPECT_LT(ec.max_tilt, 0.01);
  EXPECT_LT(es.max_trans, 0.15);
  EXPECT_LT(es.max_tilt, 0.01);
  for (std::size_t i = 1; i < r.causal.size(); ++i) {ASSERT_GT(r.causal[i].t_ns, r.causal[i - 1].t_ns);}
}

TEST(LioBackend, BridgesTwoSecondGap)
{
  SimConfig c;
  c.gap_from = 30.0;
  c.gap_to = 32.0;
  const Result r = run(testParams(), c);
  const Errors e = errors(r.causal, c.imu_T_base);
  double gap_max = 0, after_max = 0;
  for (std::size_t i = 0; i < e.t.size(); ++i) {
    if (e.t[i] > 30.0 && e.t[i] <= 32.2) {gap_max = std::max(gap_max, e.trans[i]);}
    if (e.t[i] > 35.0) {after_max = std::max(after_max, e.trans[i]);}
  }
  std::printf("gap: max %.3f m in the gap, %.3f m after, tilt %.4f, %llu IMU-only, %llu chain breaks\n",
    gap_max, after_max, e.max_tilt, static_cast<unsigned long long>(r.stats.causal_imu_only),
    static_cast<unsigned long long>(r.stats.chain_breaks));
  EXPECT_EQ(r.stats.chain_breaks, 1u);
  EXPECT_EQ(r.stats.restarts, 0u);
  EXPECT_GE(r.stats.causal_imu_only, 19u);
  EXPECT_LT(gap_max, 0.3);
  EXPECT_LT(after_max, 0.3);
  EXPECT_LT(e.max_tilt, 0.02);
}

TEST(LioBackend, ExtrinsicGivesSameBaseTrajectory)
{
  SimConfig c0, c1;
  c1.imu_T_base = gtsam::Pose3(gtsam::Rot3::Ypr(0.5, 0.1, 3.0), gtsam::Point3(0.12, -0.05, 0.25));
  const Result r0 = run(testParams(), c0), r1 = run(testParams(), c1);
  const Errors e0 = errors(r0.causal, c0.imu_T_base), e1 = errors(r1.causal, c1.imu_T_base);
  ASSERT_EQ(r0.causal.size(), r1.causal.size());
  double ss = 0;
  for (std::size_t i = 0; i < r0.causal.size(); ++i) {
    ASSERT_EQ(r0.causal[i].t_ns, r1.causal[i].t_ns);
  }
  for (std::size_t i = 0; i < e0.trans.size(); ++i) {ss += std::pow(e0.trans[i] - e1.trans[i], 2);}
  const double rms_diff = std::sqrt(ss / static_cast<double>(e0.trans.size()));
  std::printf("extrinsic: E=I max %.3f m, E!=I max %.3f m tilt %.4f, rms error difference %.4f m\n",
    e0.max_trans, e1.max_trans, e1.max_tilt, rms_diff);
  EXPECT_EQ(r1.stats.restarts, 0u);
  EXPECT_LT(e1.max_trans, 0.15);
  EXPECT_LT(e1.max_tilt, 0.01);
  EXPECT_LT(rms_diff, 0.05);
}

TEST(LioBackend, Deterministic)
{
  SimConfig c;
  c.duration = 20.0;
  const Result a = run(testParams(), c), b = run(testParams(), c);
  ASSERT_EQ(a.causal.size(), b.causal.size());
  ASSERT_EQ(a.smoothed.size(), b.smoothed.size());
  auto same = [](const stride_lio::NodeEstimate & x, const stride_lio::NodeEstimate & y) {
      return x.t_ns == y.t_ns && x.T_w_imu.matrix() == y.T_w_imu.matrix() && x.v_w == y.v_w &&
             x.bias.vector() == y.bias.vector();
    };
  for (std::size_t i = 0; i < a.causal.size(); ++i) {ASSERT_TRUE(same(a.causal[i], b.causal[i])) << i;}
  for (std::size_t i = 0; i < a.smoothed.size(); ++i) {ASSERT_TRUE(same(a.smoothed[i], b.smoothed[i])) << i;}
}

TEST(LioBackend, DropsNonSpdFactor)
{
  SimConfig c;
  c.duration = 20.0;
  c.bad_factor = 50;
  const Result r = run(testParams(), c);
  const Errors e = errors(r.causal, c.imu_T_base);
  EXPECT_EQ(r.stats.lo_drop_not_spd, 1u);
  EXPECT_EQ(r.stats.lo_used + r.stats.lo_drop_unmatched + 1, r.stats.lo_received);
  EXPECT_EQ(r.stats.restarts, 0u);
  EXPECT_LT(e.max_trans, 0.15);
}

TEST(LioBackend, NoOutputBeforeFirstFactor)
{
  stride_lio::LioBackend be(testParams());
  for (int m = 0; m < 400; ++m) {
    be.addImu(kT0 + m * 5000000LL, gtsam::Vector3(0, 0, kG), gtsam::Vector3::Zero());
    if (m % 20 == 0) {be.addNodeRequest(kT0 + m * 5000000LL);}
  }
  be.finish();
  EXPECT_FALSE(be.initialized());
  EXPECT_TRUE(be.takeCausal().empty());
  EXPECT_GT(be.stats().nodes, 15u);
}

}  // namespace
