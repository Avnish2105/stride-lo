// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Cold INIT while moving (DECISIONS I76): the robot never stands still at the start. STRIDE must
// start from motion within init.moving_after + init.moving_window, with a usable gyro bias and
// no confidently wrong factor.
#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {

/// The scenario's loop route without the initial standstill.
Trajectory movingLoop(double hx, double hy)
{
  Trajectory t(Vec3(-hx, -hy, 0.5), 0.0);
  for (int l = 0; l < 2; ++l) {
    t.moveTo(Vec3(hx, -hy, 0.5), 0.8).turnTo(M_PI / 2, 1.2);
    t.moveTo(Vec3(hx, hy, 0.5), 0.8).turnTo(M_PI, 1.2);
    t.moveTo(Vec3(-hx, hy, 0.5), 0.8).turnTo(-M_PI / 2, 1.2);
    t.moveTo(Vec3(-hx, -hy, 0.5), 0.8).turnTo(0.0, 1.2);
  }
  return t;
}

struct Case
{
  const char * name;
  double hx, hy;
};

}  // namespace

TEST(MovingInitSim, StartsWhileWalking)
{
  // The simulated gait ramps up over ~1 s (4 mm in the first second), so a standstill INIT may
  // still win where it legitimately completes; the moving INIT must carry the others.
  int moving = 0;
  for (const Case c : {Case{"room", 3.5, 2.5}, Case{"warehouse", 7.0, 4.0}, Case{"crowd", 4.0, 2.5}}) {
    Scenario sc = makeScenario(c.name, 1);
    sc.trajectory = movingLoop(c.hx, c.hy);
    const Config cfg = syntheticConfig(sc, true);
    const RunOutput out = runScenario(sc, cfg, RunOptions{});
    const double first = out.poses.empty() ? -1.0 : toSec(out.poses.front().t);
    const Vec3 bias_err = out.diagnostics.gyro_bias - sc.imu.gyro_bias;
    std::printf("%-10s %s | first pose %.1f s, moving_init %d, bias error %.4f rad/s\n", c.name,
      out.metrics.summary().c_str(), first, out.diagnostics.moving_init ? 1 : 0, bias_err.norm());
    moving += out.diagnostics.moving_init ? 1 : 0;
    EXPECT_GE(first, 0.0) << c.name;
    EXPECT_LE(first, cfg.init.moving_after + cfg.init.moving_window + 0.5) << c.name;
    EXPECT_EQ(out.metrics.false_accepts, 0) << c.name;
    EXPECT_LT(bias_err.norm(), 2e-3) << c.name;
  }
  EXPECT_GE(moving, 2);
}

TEST(MovingInitSim, OffWaitsForAStandstill)
{
  Scenario sc = makeScenario("room", 1);
  sc.trajectory = movingLoop(3.5, 2.5);
  Config cfg = syntheticConfig(sc, true);
  cfg.init.moving_after = 0.0;
  const RunOutput out = runScenario(sc, cfg, RunOptions{});
  EXPECT_FALSE(out.diagnostics.moving_init);
  // only the standstill after the route ends (or none) completes INIT
  const double first = out.poses.empty() ? 1e9 : toSec(out.poses.front().t);
  std::printf("moving INIT off: first pose %.1f s\n", first);
  EXPECT_GT(first, 10.0);
}
