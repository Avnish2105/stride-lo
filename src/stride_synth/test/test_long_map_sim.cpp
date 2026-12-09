// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Long map (DECISIONS I53) end to end on the synthetic station: a train that leaves, a revisit
// after the 30 s map forgot the hall, and a long map corrupted on purpose mid-run.
#include <gtest/gtest.h>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {
std::uint64_t status(const RunOutput & o, LongStatus s)
{
  return o.diagnostics.long_status[static_cast<std::size_t>(s)];
}
}  // namespace

TEST(LongMapSim, StationTrainLeavesNoFalseAccept)
{
  const Scenario sc = makeScenario("revisit_station", 1);
  Config base = syntheticConfig(sc, true);
  Config cfg = base;
  cfg.long_map.enable = true;
  const RunOutput off = runScenario(sc, base, RunOptions{});
  const RunOutput on = runScenario(sc, cfg, RunOptions{});
  EXPECT_EQ(on.metrics.false_accepts, 0);
  EXPECT_EQ(on.diagnostics.losts, 0u);
  EXPECT_GT(status(on, LongStatus::USED), 500u);
  EXPECT_GT(status(on, LongStatus::SUSPENDED), 0u) << "the leaving train should be noticed";
  EXPECT_EQ(on.diagnostics.long_flushes, 0u);
  // worst case = today's STRIDE: accuracy not worse beyond noise
  EXPECT_LE(on.metrics.rpe_trans_pct, off.metrics.rpe_trans_pct * 1.1 + 0.005);
  EXPECT_GE(on.metrics.accepted, off.metrics.accepted - 10);
}

TEST(LongMapSim, CorruptedLongMapIsFlushedAndTrackingRecovers)
{
  const Scenario sc = makeScenario("revisit_station", 1);
  Config cfg = syntheticConfig(sc, true);
  cfg.long_map.enable = true;
  RunOptions opt;
  bool corrupted = false;
  Vec6 shift = Vec6::Zero();
  shift[2] = 2.0 * kDegToRad;   // every submap rotated 2 deg and moved 0.3 m: a wrong map
  shift[3] = 0.3;
  opt.on_scan_pipeline = [&](Pipeline & p, const ScanResult & r) {
      if (!corrupted && toSec(r.t_ref) > 100.0) {
        LongMap & lm = p.longMapForTest();
        for (const auto & s : lm.submaps()) {if (s.valid) {lm.transformSubmap(s.id, expRT(shift));}}
        corrupted = true;
      }
    };
  const RunOutput o = runScenario(sc, cfg, opt);
  ASSERT_TRUE(corrupted);
  EXPECT_EQ(o.metrics.false_accepts, 0);
  EXPECT_EQ(o.diagnostics.losts, 0u);
  const std::uint64_t refused = status(o, LongStatus::CHI2) + status(o, LongStatus::SUBMAP) +
    status(o, LongStatus::NOT_CONVERGED) + status(o, LongStatus::MOTION_PRIOR);
  EXPECT_GT(refused + o.diagnostics.long_flushes, 0u) << "the corrupted map went unnoticed";
  // after the flush/blacklist the long map is rebuilt and used again
  EXPECT_GT(status(o, LongStatus::USED), 500u);
}
