// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Graph pose jump the seed gate cannot see (GrandTour ALB-2 / ARC-5): the robot estimator's pose
// steps sideways inside one scan interval, the seed carries the step, and the correct solve
// fails the seed-deviation check. integrity.seed_dev_lo_check accepts it when LO's own velocity
// predicts the solve, as a fallback-seeded scan (Σ widened); hard rule 2 still holds.
#include <gtest/gtest.h>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {

/// Graph odometry from the true trajectory at 100 Hz, up to 0.3 s ahead of the last scan,
/// with a permanent sideways jump of `jump` m (base y) from `t_jump` on.
struct GraphFeed
{
  const Scenario & sc;
  double t_jump;
  double jump;
  double next{0.0};
  void operator()(Pipeline & p, const ScanResult & r)
  {
    const double until = toSec(r.t_ref) + 0.3;
    for (; next <= until; next += 0.01) {
      GraphOdomSample s;
      s.t = fromSec(next);
      s.T_odom_base = sc.trajectory.pose(next) * SE3(SO3(), Vec3(0.0, next >= t_jump ? jump : 0.0, 0.0));
      const double h = 1e-3;
      const SE3 d = sc.trajectory.pose(next).inverse() * sc.trajectory.pose(next + h);
      s.v_base = d.translation() / h;
      s.w_base = d.so3().log() / h;
      p.addGraphOdom(s);
    }
  }
};

RunMetrics run(const Scenario & sc, bool rescue)
{
  Config cfg = syntheticConfig(sc, true);
  // the GrandTour gate setting; v_max wide enough that a 35 cm step passes the speed limit,
  // as the 26-45 cm steps did on the robot
  cfg.seed.graph_max_dev = 0.5;
  cfg.integrity.v_max = 5.0;
  cfg.integrity.seed_dev_lo_check = rescue;
  EXPECT_TRUE(validate(cfg).empty());
  GraphFeed feed{sc, 12.05, 0.35};
  RunOptions opt;
  opt.on_scan_pipeline = [&](Pipeline & p, const ScanResult & s) {feed(p, s);};
  const RunOutput out = runScenario(sc, cfg, opt);
  std::printf("graph jump rescue=%d  %s\n", rescue ? 1 : 0, out.metrics.summary().c_str());
  return out.metrics;
}

}  // namespace

TEST(GraphJumpSim, CorrectSolveIsKeptWhenLoVelocityPredictsIt)
{
  const Scenario sc = makeScenario("room", 1);
  const RunMetrics off = run(sc, false);
  const RunMetrics on = run(sc, true);
  EXPECT_EQ(off.false_accepts, 0);
  EXPECT_EQ(on.false_accepts, 0);
  EXPECT_GE(off.rejected, 1);          // the jump is rejected as seed_deviation
  EXPECT_LT(on.rejected, off.rejected);
  EXPECT_LE(on.max_lost_s, off.max_lost_s);
}
