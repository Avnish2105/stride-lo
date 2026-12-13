// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// The fault-injection suite of docs/DESIGN.md on synthetic data (runs on every commit):
// injected faults must never yield a tight wrong factor (false accept = NEES > 40), and the
// nominal scenes must meet the accuracy / availability targets.
#include <gtest/gtest.h>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

class FaultSuite : public ::testing::TestWithParam<std::string> {};

namespace {
void expectNoFalseAccepts(const std::string & name, bool lidar_only, bool gap_terms = false,
  bool keep_map = false)
{
  const Scenario sc = makeScenario(name, 1);
  Config cfg = syntheticConfig(sc, true);
  cfg.imu.enabled = !lidar_only;
  if (gap_terms) {
    // the GrandTour gap Σ terms (I46): activates the gap-scaled gyro limit (I71) everywhere
    cfg.cov.gap_rot_deg_per_s = 5.0;
    cfg.cov.gap_trans_per_s = 0.5;
  }
  if (keep_map) {
    // re-INIT keeps the old map, placement at the looser 0.4 x inlier_min (I77)
    cfg.recovery.keep_map = true;
    cfg.recovery.keep_map_inlier_scale = 0.4;
  }
  ASSERT_TRUE(validate(cfg).empty());
  RunOptions opt;
  const RunOutput out = runScenario(sc, cfg, opt);
  std::printf("%-14s %s | re-INIT kept %llu\n", name.c_str(), out.metrics.summary().c_str(),
    static_cast<unsigned long long>(out.diagnostics.reinit_kept));
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_GT(out.metrics.factors, 0);
  if (sc.expect_degenerate) {
    // every factor of a degenerate scene must say so
    int degenerate = 0;
    for (const auto & f : out.factors) {degenerate += (f.f.num_degenerate > 0) ? 1 : 0;}
    EXPECT_GT(degenerate, out.metrics.factors * 9 / 10);
  }
}
}  // namespace

TEST_P(FaultSuite, NoFalseAccepts) {expectNoFalseAccepts(GetParam(), false);}

INSTANTIATE_TEST_SUITE_P(Design, FaultSuite, ::testing::ValuesIn(faultSuiteNames()));

class FaultSuiteGapTerms : public ::testing::TestWithParam<std::string> {};
TEST_P(FaultSuiteGapTerms, NoFalseAccepts) {expectNoFalseAccepts(GetParam(), false, true);}
INSTANTIATE_TEST_SUITE_P(Design, FaultSuiteGapTerms, ::testing::ValuesIn(faultSuiteNames()));

// The same faults with the kept-map re-INIT (I77, opt-in).
class FaultSuiteKeepMap : public ::testing::TestWithParam<std::string> {};
TEST_P(FaultSuiteKeepMap, NoFalseAccepts) {expectNoFalseAccepts(GetParam(), false, false, true);}
INSTANTIATE_TEST_SUITE_P(Design, FaultSuiteKeepMap, ::testing::ValuesIn(faultSuiteNames()));

// The same faults seen by a 32-beam spinning LiDAR (PointCloud2-class sensors).
std::vector<std::string> spinningFaultSuite()
{
  std::vector<std::string> names = faultSuiteNames();
  for (auto & n : names) {n += "@spinning";}
  return names;
}
INSTANTIATE_TEST_SUITE_P(Spinning, FaultSuite, ::testing::ValuesIn(spinningFaultSuite()));

// The same faults with no IMU at all (imu.enabled false, I65): constant-velocity deskew/seed.
class LidarOnlyFaultSuite : public ::testing::TestWithParam<std::string> {};
TEST_P(LidarOnlyFaultSuite, NoFalseAccepts) {expectNoFalseAccepts(GetParam(), true);}
INSTANTIATE_TEST_SUITE_P(Design, LidarOnlyFaultSuite, ::testing::ValuesIn(faultSuiteNames()));

TEST(Nominal, RoomMeetsAccuracyTargets)
{
  const Scenario sc = makeScenario("room", 1);
  const Config cfg = syntheticConfig(sc, true);
  const RunOutput out = runScenario(sc, cfg, RunOptions());
  std::printf("room           %s\n", out.metrics.summary().c_str());
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_LT(out.metrics.rpe_trans_pct, 1.0);
  EXPECT_LT(out.metrics.rpe_rot_deg_per_m, 0.1);
  EXPECT_GE(out.metrics.availability, 0.98);
  EXPECT_EQ(out.metrics.chain_breaks, 0u);
}

// Room -> 70 m featureless corridor -> room (DECISIONS I66): at the corridor exit the solve snaps
// the drift accumulated along the corridor axis onto the end wall. With cov.post_degenerate_scale
// 0, seed 1 gives one factor with NEES 68.
TEST(Nominal, CorridorExitHasNoFalseAccepts)
{
  const Scenario sc = makeScenario("demo", 1);
  const Config cfg = syntheticConfig(sc, true);
  const RunOutput out = runScenario(sc, cfg, RunOptions());
  std::printf("demo           %s\n", out.metrics.summary().c_str());
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_GE(out.metrics.availability, 0.98);
  EXPECT_EQ(out.metrics.chain_breaks, 0u);
}

TEST(Nominal, SpinningRoomMeetsAccuracyTargets)
{
  const Scenario sc = makeScenario("room@spinning", 1);
  const Config cfg = syntheticConfig(sc, true);
  const RunOutput out = runScenario(sc, cfg, RunOptions());
  std::printf("room@spinning  %s\n", out.metrics.summary().c_str());
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_LT(out.metrics.rpe_trans_pct, 1.0);
  EXPECT_LT(out.metrics.rpe_rot_deg_per_m, 0.1);
  EXPECT_GE(out.metrics.availability, 0.98);
  EXPECT_EQ(out.metrics.chain_breaks, 0u);
}

TEST(Nominal, LidarOnlyRoomTracksWithHealthyFactors)
{
  // Declared LiDAR-only is a mode, not a fault: factors say LIDAR_ONLY, not IMU_MISSING, are
  // mostly health OK, and the map keeps growing (I65). Looser accuracy than with a gyro.
  const Scenario sc = makeScenario("room", 1);
  Config cfg = syntheticConfig(sc, true);
  cfg.imu.enabled = false;
  const RunOutput out = runScenario(sc, cfg, RunOptions());
  std::printf("room lidar-only %s\n", out.metrics.summary().c_str());
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_LT(out.metrics.rpe_trans_pct, 0.5);
  EXPECT_LT(out.metrics.rpe_rot_deg_per_m, 0.1);
  EXPECT_GE(out.metrics.availability, 0.98);
  int ok = 0;
  for (const auto & f : out.factors) {
    EXPECT_TRUE(f.f.flags & flags::LIDAR_ONLY);
    EXPECT_FALSE(f.f.flags & (flags::IMU_MISSING | flags::DESKEW_FALLBACK | flags::GYRO_GATE_DISABLED));
    ok += f.f.health == health::OK ? 1 : 0;
  }
  EXPECT_GT(ok, out.metrics.factors * 9 / 10);
}

TEST(Nominal, OverlapModeEmitsKeyframes)
{
  const Scenario sc = makeScenario("warehouse", 2);
  const Config cfg = syntheticConfig(sc, false);
  RunOptions opt;
  opt.use_requests = false;
  const RunOutput out = runScenario(sc, cfg, opt);
  EXPECT_EQ(out.metrics.false_accepts, 0);
  EXPECT_GT(out.metrics.factors, 5);
  EXPECT_LT(out.metrics.factors, out.metrics.scans / 2);   // keyframes, not every scan
}

TEST(Recovery, GyroSpikeDoesNotCascadeWithGapScaledLimit)
{
  // One bad gyro interval stays inside every later check (the interval starts at the last
  // accepted scan), so the rejects cascade. integrity.gyro_gap_scale lets the limit grow with
  // the gap factor's rotation sigma: the run recovers after the spike, still 0 false accepts.
  const Scenario sc = makeScenario("gyro_spike", 1);
  auto run = [&](double scale) {
      Config cfg = syntheticConfig(sc, true);
      cfg.cov.gap_rot_deg_per_s = 5.0;
      cfg.cov.gap_trans_per_s = 0.5;
      cfg.integrity.gyro_gap_scale = scale;
      EXPECT_TRUE(validate(cfg).empty());
      RunOptions opt;
      return runScenario(sc, cfg, opt).metrics;
    };
  const RunMetrics off = run(0.0);
  const RunMetrics on = run(1.0);
  std::printf("gyro_spike off %s\n", off.summary().c_str());
  std::printf("gyro_spike on  %s\n", on.summary().c_str());
  EXPECT_EQ(off.false_accepts, 0);
  EXPECT_EQ(on.false_accepts, 0);
  EXPECT_GE(off.rejected, 5);        // the cascade: a LOST
  EXPECT_LE(on.rejected, 2);
  EXPECT_LT(on.max_lost_s, 0.5);
  EXPECT_EQ(on.chain_breaks, 0u);
}
