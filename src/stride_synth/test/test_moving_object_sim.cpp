// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Moving-object re-solve (DECISIONS I57): a departing train fools plain LiDAR odometry; a
// witness (legs / robot estimator, here: ground truth) disagrees, and the static re-solve from
// the witness pose recovers a LiDAR-only factor. A lying witness must never produce a tight
// wrong factor.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {

/// Feeds witness source 0 at 100 Hz, up to 0.3 s ahead of the last processed scan:
///   slipping legs: every true step plus a body-frame velocity bias (integrated);
///   broken: the true pose with an offset bias * t in the body frame (jumps at every turn).
struct WitnessFeed
{
  const Scenario & sc;
  Vec3 bias_v{Vec3::Zero()};
  bool broken{false};
  bool as_graph{false};                ///< feed graph odometry (addGraphOdom) instead of witness 0
  double slip_from{0.0};               ///< the slip starts here [s] (after INIT for a graph feed)
  double next{0.0};
  SE3 W{}, P{}, Wp{};
  void operator()(Pipeline & p, const ScanResult & r)
  {
    const double until = toSec(r.t_ref) + 0.3;
    for (; next <= until; next += 0.01) {
      const SE3 Pn = sc.trajectory.pose(next);
      if (broken) {
        W = Pn * SE3(SO3(), bias_v * next);
      } else {
        W = next == 0.0 ? Pn : W * (P.inverse() * Pn) *
          SE3(SO3(), next >= slip_from ? Vec3(bias_v * 0.01) : Vec3::Zero());
      }
      GraphOdomSample s;
      s.t = fromSec(next);
      s.T_odom_base = W;
      if (as_graph) {
        // body twist of the fed stream (backward difference over the 0.01 s step)
        if (next > 0.0) {
          const Vec6 xi = logRT(Wp.inverse() * W) / 0.01;
          s.w_base = xi.head<3>();
          s.v_base = xi.tail<3>();
        }
        p.addGraphOdom(s);
      } else {
        p.addWitness(0, s);
      }
      P = Pn;
      Wp = W;
    }
  }
};

struct MRun
{
  RunOutput out;
  std::vector<SE3> poses;
  int resolved{0}, attempted{0}, flagged{0};
};

MRun run(const Scenario & sc, const Config & cfg, WitnessFeed * feed)
{
  MRun r;
  RunOptions opt;
  opt.verbose = std::getenv("MO_VERBOSE") != nullptr && feed != nullptr;
  opt.on_scan_pipeline = [&](Pipeline & p, const ScanResult & s) {
      if (s.pose_valid) {r.poses.push_back(s.T_odom_lidar);}
      if (s.resolve != 0) {++r.attempted;}
      if (s.resolve > 0) {++r.resolved;}
      if (feed) {(*feed)(p, s);}
    };
  r.out = runScenario(sc, cfg, opt);
  for (const auto & f : r.out.factors) {
    if (f.f.flags & flags::MOVING_OBJECT_REMOVED) {++r.flagged;}
  }
  return r;
}

/// The pre-I60 behaviour: no consistency floors, no re-solve (the plain-LiDAR reference).
Config plainConfig(const Scenario & sc)
{
  Config c = syntheticConfig(sc, true);
  c.witness.resolve = false;
  c.cov.graph_check_min = 0.0;
  c.cov.graph_check_rot_min_deg = 0.0;
  return c;
}

Config witnessConfig(const Scenario & sc, bool resolve)
{
  Config c = syntheticConfig(sc, true);
  c.witness.count = 1;
  c.cov.graph_check_min = 0.04;
  c.cov.graph_check_rot_min_deg = 0.4;
  c.witness.resolve = resolve;
  return c;
}

void print(const char * what, const MRun & r)
{
  std::printf("%-34s %s | re-solve %d/%d, flagged factors %d\n   reasons:", what,
    r.out.metrics.summary().c_str(), r.resolved, r.attempted, r.flagged);
  const auto & d = r.out.diagnostics;
  for (std::size_t k = 1; k < d.reject_reasons.size(); ++k) {
    if (d.reject_reasons[k]) {
      std::printf(" %s=%llu", toString(static_cast<RejectReason>(k)),
        static_cast<unsigned long long>(d.reject_reasons[k]));
    }
  }
  std::printf(" | losts=%llu\n", static_cast<unsigned long long>(d.losts));
}

bool samePoses(const MRun & a, const MRun & b)
{
  if (a.poses.size() != b.poses.size()) {return false;}
  for (std::size_t i = 0; i < a.poses.size(); ++i) {
    if (std::memcmp(a.poses[i].data(), b.poses[i].data(), 7 * sizeof(double)) != 0) {return false;}
  }
  return true;
}

}  // namespace

TEST(MovingObjectSim, DepartingTrainIsRemoved)
{
  for (const char * name : {"departing_train", "walking_train"}) {
    const Scenario sc = makeScenario(name, 1);
    const MRun plain = run(sc, plainConfig(sc), nullptr);
    WitnessFeed f1{sc};
    const MRun widen = run(sc, witnessConfig(sc, false), &f1);
    WitnessFeed f2{sc};
    const MRun fixed = run(sc, witnessConfig(sc, true), &f2);
    std::printf("== %s\n", name);
    print("plain", plain);
    print("witness widens Σ", widen);
    print("witness + re-solve", fixed);
    // the scenario is a real trap for plain LiDAR odometry
    EXPECT_GT(plain.out.metrics.false_accepts, 0) << name;
    // the re-solve removes the train: no confidently wrong factor, and it is used
    EXPECT_EQ(fixed.out.metrics.false_accepts, 0) << name;
    EXPECT_GT(fixed.resolved, 0) << name;
    EXPECT_GT(fixed.flagged, 0) << name;
  }
}

TEST(MovingObjectSim, LyingWitnessNeverProducesATightWrongFactor)
{
  const Scenario sc = makeScenario("room", 1);
  const MRun off = run(sc, plainConfig(sc), nullptr);
  print("room, no witness", off);
  for (const bool broken : {false, true}) {
    WitnessFeed feed{sc, Vec3(0.8, 0.0, 0.0), broken};   // 8 cm per 0.1 s
    const MRun on = run(sc, witnessConfig(sc, true), &feed);
    print(broken ? "room, broken witness + re-solve" : "room, slipping witness + re-solve", on);
    EXPECT_EQ(on.out.metrics.false_accepts, 0);
    EXPECT_EQ(on.resolved, 0) << "LiDAR alone must not agree with a lying witness in a static room";
    EXPECT_TRUE(samePoses(off, on));
  }
}

TEST(MovingObjectSim, TruthfulWitnessInAStaticSceneChangesNothing)
{
  const Scenario sc = makeScenario("room", 1);
  const MRun off = run(sc, plainConfig(sc), nullptr);
  WitnessFeed feed{sc};
  const MRun on = run(sc, witnessConfig(sc, true), &feed);
  print("room, truthful witness + re-solve", on);
  EXPECT_EQ(on.out.metrics.false_accepts, 0);
  EXPECT_LE(on.attempted, static_cast<int>(on.poses.size()) / 50);
}

/// Max |x| difference (the corridor axis, output frame) between two runs, over common poses.
static double maxAlongCorridor(const MRun & a, const MRun & b)
{
  double m = 0.0;
  const std::size_t n = std::min(a.poses.size(), b.poses.size());
  for (std::size_t i = 0; i < n; ++i) {
    m = std::max(m, std::abs(a.poses[i].translation().x() - b.poses[i].translation().x()));
  }
  return m;
}

// DECISIONS I75: along an axis LiDAR cannot see, a re-solve keeps LiDAR's own value, not the
// witness's. A witness slipping 8 cm per scan along a featureless corridor must not drag the pose.
TEST(MovingObjectSim, CorridorReSolveKeepsLidarAlongTheWeakAxis)
{
  const Scenario sc = makeScenario("corridor", 1);
  const MRun ref = run(sc, witnessConfig(sc, true), nullptr);
  WitnessFeed feed{sc, Vec3(0.8, 0.0, 0.0)};
  const MRun on = run(sc, witnessConfig(sc, true), &feed);
  print("corridor, no witness", ref);
  print("corridor, slipping witness + re-solve", on);
  const double dx = maxAlongCorridor(ref, on);
  std::printf("   max |dx| vs no witness: %.3f m\n", dx);
  EXPECT_EQ(on.out.metrics.false_accepts, 0);
  // Before I75 the re-solve took the witness's x: 57.8 m off. Now only the two runs'
  // dead-reckoning of the unobservable axis differs (~2.2 m over the 44 m route).
  EXPECT_LT(dx, 5.0);
}

// DECISIONS I75: graph odometry that consumes STRIDE's factors (the default) never starts a
// re-solve; declared independent, it may.
TEST(MovingObjectSim, ConsumerGraphNeverStartsAReSolve)
{
  const Scenario sc = makeScenario("corridor", 1);
  for (const bool independent : {false, true}) {
    Config c = witnessConfig(sc, true);
    c.witness.count = 0;
    c.witness.graph_independent = independent;
    WitnessFeed feed{sc, Vec3(0.8, 0.0, 0.0)};
    feed.as_graph = true;
    feed.slip_from = 4.0;   // a graph slipping during the standstill would hold INIT off
    const MRun r = run(sc, c, &feed);
    print(independent ? "corridor, independent slipping graph" : "corridor, consumer slipping graph", r);
    EXPECT_EQ(r.out.metrics.false_accepts, 0);
    if (independent) {
      EXPECT_GT(r.attempted, 0);
    } else {
      EXPECT_EQ(r.attempted, 0);
    }
  }
}
