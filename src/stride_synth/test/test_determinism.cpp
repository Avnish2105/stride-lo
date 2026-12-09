// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Same input -> bit-identical output (docs/DESIGN.md "Deterministic replay").
#include <gtest/gtest.h>

#include <cstring>
#include <functional>

#include "stride_synth/runner.hpp"

using namespace stride;
using namespace stride::synth;

namespace {
std::uint64_t fnv(std::uint64_t h, const void * data, std::size_t n)
{
  const auto * p = static_cast<const unsigned char *>(data);
  for (std::size_t i = 0; i < n; ++i) {h ^= p[i]; h *= 1099511628211ULL;}
  return h;
}

std::uint64_t runHash(const std::string & name, int threads,
  const std::function<void(Config &)> & tweak = nullptr, double t_max = 20.0)
{
  const Scenario sc = makeScenario(name, 3);
  Config cfg = syntheticConfig(sc, true);
  cfg.threads.num_threads = threads;
  if (tweak) {tweak(cfg);}
  std::uint64_t h = 1469598103934665603ULL;
  RunOptions opt;
  opt.t_max = t_max;
  opt.on_scan = [&](const ScanResult & r) {
      h = fnv(h, &r.verdict, sizeof(r.verdict));
      h = fnv(h, r.T_odom_lidar.data(), 7 * sizeof(double));
      for (const stride::FactorOut & f : r.factors) {
        h = fnv(h, f.T_ij.data(), 7 * sizeof(double));
        h = fnv(h, f.covariance.data(), 36 * sizeof(double));
        h = fnv(h, &f.flags, sizeof(f.flags));
      }
    };
  runScenario(sc, cfg, opt);
  return h;
}
}  // namespace

TEST(Determinism, SameInputGivesBitIdenticalOutput)
{
  const std::uint64_t a = runHash("crowd", 2);
  const std::uint64_t b = runHash("crowd", 2);
  EXPECT_EQ(a, b);
}

// Spinning LiDAR with the scan-line filter (knn.line_ratio, I64): removal is serial and ordered.
TEST(Determinism, SpinningWithLineFilterIsBitIdentical)
{
  const std::uint64_t a = runHash("crowd@spinning", 2);
  const std::uint64_t b = runHash("crowd@spinning", 2);
  EXPECT_EQ(a, b);
}

// LiDAR-only (imu.enabled false, I65): constant-velocity deskew and the gap suppression.
TEST(Determinism, LidarOnlyIsBitIdentical)
{
  auto off = [](Config & c) {c.imu.enabled = false;};
  EXPECT_EQ(runHash("crowd", 2, off), runHash("crowd", 2, off));
  EXPECT_NE(runHash("crowd", 2, off), runHash("crowd", 2));
}

// Long map (I53) is opt-in: with long_map.enable = false no other long_map value matters.
TEST(Determinism, LongMapOffIsIdenticalWhateverItsParameters)
{
  const std::uint64_t a = runHash("crowd", 2);
  const std::uint64_t b = runHash("crowd", 2, [](Config & c) {
        c.long_map.enable = false;
        c.long_map.horizon = 77.0;
        c.long_map.voxel = 0.9;
        c.long_map.association = 0;
        c.long_map.chi2 = 1.0;
        c.long_map.gain = 1.0;
        c.limits.long_map_capacity = 123;
      });
  EXPECT_EQ(a, b);
}

TEST(Determinism, LongMapOnIsBitIdenticalToo)
{
  auto on = [](Config & c) {c.long_map.enable = true;};
  const std::uint64_t a = runHash("revisit_station", 2, on, 60.0);
  const std::uint64_t b = runHash("revisit_station", 2, on, 60.0);
  EXPECT_EQ(a, b);
  EXPECT_NE(a, runHash("revisit_station", 2, nullptr, 60.0)) << "long map had no effect";
}
