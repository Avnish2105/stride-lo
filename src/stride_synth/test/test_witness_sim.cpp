// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Witness sources (DECISIONS I55): optional feedback (legs, VIO, ...) compared with LO's step.
// They may only widen Σ: the registration result must not change at all (hard rule 1).
#include <gtest/gtest.h>

#include <cstring>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {

/// Feeds witness source 0 from the true trajectory (+ a constant body-frame velocity bias),
/// 100 Hz, up to 0.3 s ahead of the last processed scan.
struct WitnessFeed
{
  const Scenario & sc;
  Vec3 bias_v{Vec3::Zero()};   ///< m/s, base frame
  double next{0.0};
  void operator()(Pipeline & p, const ScanResult & r)
  {
    const double until = toSec(r.t_ref) + 0.3;
    for (; next <= until; next += 0.01) {
      GraphOdomSample s;
      s.t = fromSec(next);
      SE3 T = sc.trajectory.pose(next);
      T = T * SE3(SO3(), bias_v * next);   // drifts along the body x axis
      s.T_odom_base = T;
      p.addWitness(0, s);
    }
  }
};

struct WRun
{
  RunOutput out;
  std::vector<SE3> poses;
  std::vector<Mat6> covs;
};

WRun run(const Scenario & sc, const Config & cfg, WitnessFeed * feed)
{
  WRun r;
  RunOptions opt;
  opt.on_scan_pipeline = [&](Pipeline & p, const ScanResult & s) {
      if (s.pose_valid) {r.poses.push_back(s.T_odom_lidar);}
      if (feed) {(*feed)(p, s);}
    };
  r.out = runScenario(sc, cfg, opt);
  for (const auto & f : r.out.factors) {r.covs.push_back(f.f.covariance);}
  return r;
}

bool samePoses(const WRun & a, const WRun & b)
{
  if (a.poses.size() != b.poses.size()) {return false;}
  for (std::size_t i = 0; i < a.poses.size(); ++i) {
    if (std::memcmp(a.poses[i].data(), b.poses[i].data(), 7 * sizeof(double)) != 0) {return false;}
  }
  return true;
}

/// Widening only (I55): the re-solve (I57, on by default) has its own test.
Config plainConfig(const Scenario & sc)
{
  Config c = syntheticConfig(sc, true);
  c.witness.resolve = false;
  c.cov.graph_check_min = 0.0;
  c.cov.graph_check_rot_min_deg = 0.0;
  return c;
}

Config witnessConfig(const Scenario & sc)
{
  Config c = plainConfig(sc);
  c.witness.count = 1;
  c.cov.graph_check_min = 0.04;
  c.cov.graph_check_rot_min_deg = 0.4;
  return c;
}

}  // namespace

TEST(WitnessSim, NoSamplesIsBitIdentical)
{
  const Scenario sc = makeScenario("room", 1);
  const WRun a = run(sc, syntheticConfig(sc, true), nullptr);   // defaults
  Config c = syntheticConfig(sc, true);
  c.witness.count = 2;   // sources configured, nothing received
  const WRun b = run(sc, c, nullptr);
  ASSERT_TRUE(samePoses(a, b));
  ASSERT_EQ(a.covs.size(), b.covs.size());
  for (std::size_t i = 0; i < a.covs.size(); ++i) {EXPECT_EQ(a.covs[i], b.covs[i]);}
}

TEST(WitnessSim, TruthfulWitnessRarelyInflates)
{
  const Scenario sc = makeScenario("room", 1);
  const WRun off = run(sc, plainConfig(sc), nullptr);
  WitnessFeed feed{sc};
  const WRun on = run(sc, witnessConfig(sc), &feed);
  EXPECT_TRUE(samePoses(off, on)) << "a witness must never change the registration";
  EXPECT_EQ(on.out.metrics.false_accepts, 0);
  int widened = 0;
  for (std::size_t i = 0; i < std::min(off.covs.size(), on.covs.size()); ++i) {
    if (on.covs[i].trace() > off.covs[i].trace() * 1.001) {++widened;}
  }
  EXPECT_LT(widened, static_cast<int>(on.covs.size()) / 50) << "truthful witness widened " << widened;
}

TEST(WitnessSim, LyingWitnessWidensButNeverMovesThePose)
{
  const Scenario sc = makeScenario("room", 1);
  const WRun off = run(sc, plainConfig(sc), nullptr);
  WitnessFeed feed{sc, Vec3(0.8, 0.0, 0.0)};   // 8 cm per 0.1 s: slipping legs
  const WRun on = run(sc, witnessConfig(sc), &feed);
  EXPECT_TRUE(samePoses(off, on)) << "a witness must never change the registration";
  EXPECT_EQ(on.out.metrics.false_accepts, 0);
  ASSERT_EQ(off.covs.size(), on.covs.size());
  int widened = 0;
  for (std::size_t i = 0; i < on.covs.size(); ++i) {
    // only ever wider
    EXPECT_GE(on.covs[i].trace(), off.covs[i].trace() * (1.0 - 1e-12));
    if (on.covs[i].bottomRightCorner<3, 3>().trace() > off.covs[i].bottomRightCorner<3, 3>().trace() + 1e-4) {
      ++widened;
    }
  }
  EXPECT_GT(widened, static_cast<int>(on.covs.size()) / 2);
}
