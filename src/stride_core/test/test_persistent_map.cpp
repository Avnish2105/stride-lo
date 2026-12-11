// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Persistent 1 km map (map.persistent, DECISIONS I56): confirmed-static rule, free-space
// carving of a parked object that left, L-inf cube crop, farthest-first eviction, fixed voxel
// size, no allocation after construction.
#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <new>

#include "stride_core/map/local_map.hpp"
#include "stride_core/registration/point_covariance.hpp"
#include "stride_core/registration/registration.hpp"
#include "test_common.hpp"

// ---- allocation counter (this test binary only)
// Not in sanitizer builds (STRIDE_SANITIZER_BUILD): the sanitizers own operator new/delete
// (ASan: alloc-dealloc-mismatch with their nothrow new; GCC + UBSan: -Wmismatched-new-delete).
// The tests still run there; only the zero-allocation check is skipped.
static std::atomic<long> g_allocs{0};
static std::atomic<bool> g_count{false};
#ifdef STRIDE_SANITIZER_BUILD
constexpr bool kCountsAllocations = false;
#else
constexpr bool kCountsAllocations = true;
void * operator new(std::size_t n)
{
  if (g_count.load()) {++g_allocs;}
  if (void * p = std::malloc(n ? n : 1)) {return p;}
  throw std::bad_alloc();
}
void operator delete(void * p) noexcept {std::free(p);}
void operator delete(void * p, std::size_t) noexcept {std::free(p);}
#endif

using namespace stride;

namespace {

constexpr TimeNs kSec = 1000000000LL;

Config persistentConfig()
{
  Config cfg;
  cfg.map.persistent = true;
  cfg.map.confirm_scans = 5;   // the confirmed-static rule (default keeps all)
  cfg.map.confirm_span = 3.0;
  cfg.limits.map_fine_capacity = 100000;
  cfg.limits.map_coarse_capacity = 20000;
  return cfg;
}

/// Cloud (sensor frame) of world points seen from pose T, with S4 covariances.
Cloud makeCloud(const Config & cfg, const std::vector<Vec3> & world, const SE3 & T)
{
  Cloud c(world.size());
  const SE3 Ti = T.inverse();
  for (const auto & p : world) {c.push(Ti * p, 0.0);}
  PointCovariance pc(cfg, c);
  pc.compute(c);
  return c;
}

std::vector<Vec3> room(std::mt19937_64 & rng, double step = 0.08)
{
  return test::roomPoints(12, 8, 3, step, rng, 0.003);
}

/// A parked "train": a 4 x 1 x 2 m box surface, 1.5 m in front of the +y wall.
std::vector<Vec3> train()
{
  std::vector<Vec3> p;
  for (double x = -2.0; x <= 2.0; x += 0.08) {
    for (double z = 0.0; z <= 2.0; z += 0.08) {
      p.emplace_back(x, 1.5, z);
      p.emplace_back(x, 2.5, z);
    }
  }
  for (double y = 1.5; y <= 2.5; y += 0.08) {
    for (double z = 0.0; z <= 2.0; z += 0.08) {
      p.emplace_back(-2.0, y, z);
      p.emplace_back(2.0, y, z);
    }
  }
  return p;
}

/// One clean scan as the pipeline handles it: carve, insert, observe.
void scan(LocalMap & m, const Cloud & c, const SE3 & T, TimeNs t)
{
  m.carve(c, T);
  m.insert(c, T, t);
  m.observe(c, T, t);
}

std::size_t countIn(const LocalMap & m, const Vec3 & lo, const Vec3 & hi)
{
  std::size_t n = 0;
  for (std::size_t i = 0; i < m.fine().size(); ++i) {
    const Vec3 mu = m.fine().voxels[i].mean();
    if ((mu.array() > lo.array()).all() && (mu.array() < hi.array()).all()) {++n;}
  }
  return n;
}

}  // namespace

TEST(PersistentMap, ConfirmedStaticSurvivesTheTimeToLive)
{
  const Config cfg = persistentConfig();
  std::mt19937_64 rng(1);
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  const Cloud c = makeCloud(cfg, room(rng), T);
  LocalMap m(cfg);
  m.reset(0.5);
  for (int k = 0; k < 5; ++k) {scan(m, c, T, k * kSec);}   // 5 scans over 4 s
  const std::size_t before = m.fine().size();
  m.removeStale(100 * kSec, T.translation());   // long past map.ttl (30 s)
  EXPECT_GT(m.fine().size(), before * 9 / 10);
  EXPECT_GT(m.countOld(100 * kSec), before * 9 / 10);
}

TEST(PersistentMap, UnconfirmedContentLeavesLikeTodaysMap)
{
  const Config cfg = persistentConfig();
  std::mt19937_64 rng(1);
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  const Cloud c = makeCloud(cfg, room(rng), T);
  // 4 scans over 3 s: one scan short
  LocalMap few(cfg);
  few.reset(0.5);
  for (int k = 0; k < 4; ++k) {scan(few, c, T, k * kSec);}
  few.removeStale(100 * kSec, T.translation());
  EXPECT_EQ(few.fine().size(), 0u);
  // 10 scans within 1 s: too short a span (a passing object fills a cell only briefly)
  LocalMap brief(cfg);
  brief.reset(0.5);
  for (int k = 0; k < 10; ++k) {scan(brief, c, T, k * kSec / 10);}
  brief.removeStale(100 * kSec, T.translation());
  EXPECT_EQ(brief.fine().size(), 0u);
  // young content stays, as in the recent map
  brief.insert(c, T, 100 * kSec);
  brief.removeStale(110 * kSec, T.translation());
  EXPECT_GT(brief.fine().size(), 0u);
  // default (keep all): a single scan's content outlives the time-to-live
  Config keep = cfg;
  keep.map.confirm_scans = Config{}.map.confirm_scans;
  keep.map.confirm_span = Config{}.map.confirm_span;
  LocalMap all(keep);
  all.reset(0.5);
  scan(all, c, T, 0);
  const std::size_t n = all.fine().size();
  all.removeStale(100 * kSec, T.translation());
  EXPECT_EQ(all.fine().size(), n);
}

TEST(PersistentMap, CarvingRemovesAParkedObjectThatLeft)
{
  const Config cfg = persistentConfig();
  std::mt19937_64 rng(2);
  auto with_train = room(rng);
  const auto t_pts = train();
  with_train.insert(with_train.end(), t_pts.begin(), t_pts.end());
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  LocalMap m(cfg);
  m.reset(0.5);
  const Cloud parked = makeCloud(cfg, with_train, T);
  for (int k = 0; k < 6; ++k) {scan(m, parked, T, k * kSec);}   // confirmed: 6 scans, 5 s
  const Vec3 lo(-1.9, 1.4, 0.3), hi(1.9, 2.6, 2.1);
  const std::size_t train_before = countIn(m, lo, hi);
  const std::size_t all_before = m.fine().size();
  ASSERT_GT(train_before, 20u);
  // the train left: rays now reach the wall behind it
  std::mt19937_64 rng2(3);
  const Cloud empty = makeCloud(cfg, room(rng2), T);
  for (int k = 0; k < 60; ++k) {scan(m, empty, T, 6 * kSec + k * kSec / 10);}   // 6 s
  m.removeStale(60 * kSec, T.translation());
  EXPECT_LT(countIn(m, lo, hi), train_before / 3);
  EXPECT_GT(m.fine().size(), (all_before - train_before) * 8 / 10);   // the room stays
}

TEST(PersistentMap, CubeCropIsLInf)
{
  const Config cfg = persistentConfig();
  std::mt19937_64 rng(4);
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  const Cloud c = makeCloud(cfg, room(rng), T);
  LocalMap m(cfg);
  m.reset(0.5);
  for (int k = 0; k < 5; ++k) {scan(m, c, T, k * kSec);}
  const std::size_t n = m.fine().size();
  m.removeStale(10 * kSec, Vec3(480.0, 480.0, 0.0));   // diagonal 679 m, but inside the cube
  EXPECT_EQ(m.fine().size(), n);
  m.removeStale(10 * kSec, Vec3(520.0, 0.0, 0.0));
  EXPECT_EQ(m.fine().size(), 0u);
}

TEST(PersistentMap, EvictsFarthestFirstNotOldestFirst)
{
  Config cfg = persistentConfig();
  cfg.limits.map_fine_capacity = 16000;   // about 3 rooms (sparse clouds: ~1 point per voxel)
  std::mt19937_64 rng(5);
  const auto r = room(rng, 0.25);
  LocalMap m(cfg);
  m.reset(0.5);
  // old content here, newer content 200 m away, then the robot keeps mapping here
  m.insert(makeCloud(cfg, r, SE3()), SE3(), 0);
  std::vector<Vec3> far = r;
  for (auto & p : far) {p.x() += 200.0;}
  m.insert(makeCloud(cfg, far, SE3()), SE3(), 1 * kSec);
  const Vec3 big(1e3, 1e3, 1e3);
  const std::size_t here0 = countIn(m, -big, Vec3(100.0, 1e3, 1e3));
  for (int k = 0; k < 6; ++k) {
    std::vector<Vec3> more = room(rng, 0.25);
    for (auto & p : more) {p += Vec3(8.0 * (k + 1), 0.0, 0.0);}
    m.insert(makeCloud(cfg, more, SE3()), SE3(), (2 + k) * kSec);
    ASSERT_LE(m.fine().size(), m.fine().capacity());
  }
  EXPECT_EQ(countIn(m, Vec3(100.0, -1e3, -1e3), big), 0u);   // the far, newer content went
  EXPECT_GT(countIn(m, -big, Vec3(6.5, 1e3, 1e3)), here0 / 2);   // the old local one stayed
}

TEST(PersistentMap, FixedVoxelSizeAndRecentModeUnchanged)
{
  Config on = persistentConfig();
  on.map.rebin_max_voxels = 1000;
  LocalMap m(on);
  m.reset(0.5);
  EXPECT_TRUE(m.needsRebin(1.0));   // small map: re-binning allowed
  std::mt19937_64 rng0(6);
  m.insert(makeCloud(on, room(rng0), SE3()), SE3(), 0);
  ASSERT_GT(m.fine().size(), 1000u);
  EXPECT_FALSE(m.needsRebin(1.0));  // large map: fixed voxel size
  Config off = on;
  off.map.persistent = false;
  LocalMap r(off);
  r.reset(0.5);
  EXPECT_TRUE(r.needsRebin(1.0));
  // recent mode: observe / carve are no-ops, the time-to-live removes everything
  std::mt19937_64 rng(6);
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  const Cloud c = makeCloud(off, room(rng), T);
  for (int k = 0; k < 5; ++k) {scan(r, c, T, k * kSec);}
  EXPECT_EQ(r.carve(c, T), 0u);
  r.removeStale(100 * kSec, T.translation());
  EXPECT_EQ(r.fine().size(), 0u);
}

TEST(PersistentMap, NoAllocationPerScan)
{
  Config cfg = persistentConfig();
  cfg.limits.map_fine_capacity = 12000;   // forces eviction
  std::mt19937_64 rng(7);
  std::vector<Cloud> clouds;
  for (int k = 0; k < 4; ++k) {
    auto p = room(rng, 0.25);
    for (auto & q : p) {q.x() += 5.0 * k;}
    clouds.push_back(makeCloud(cfg, p, SE3()));
  }
  LocalMap m(cfg);
  m.reset(0.5);
  scan(m, clouds[0], SE3(), 0);
  g_allocs = 0;
  g_count = true;
  for (int k = 1; k < 40; ++k) {
    scan(m, clouds[static_cast<std::size_t>(k % 4)], SE3(), k * kSec / 2);
    m.removeStale(k * kSec / 2, Vec3::Zero());
    (void)m.countOld(k * kSec / 2);
  }
  g_count = false;
  if (kCountsAllocations) {EXPECT_EQ(g_allocs.load(), 0);}
}

TEST(PersistentMap, YoungOnlySolveIgnoresOldContent)
{
  // Old content: the whole room, 10 cm off along x (drift since it was mapped). Young content:
  // only floor, ceiling and the y walls, so x is not observable from young content alone.
  Config cfg = persistentConfig();
  std::mt19937_64 rng(9);
  const auto world = test::roomPoints(10, 7, 3, 0.08, rng, 0.003);
  std::vector<Vec3> old_pts, young_pts;
  for (const auto & p : world) {
    old_pts.push_back(p + Vec3(0.10, 0.0, 0.0));
    if (std::abs(p.x()) < 4.8) {young_pts.push_back(p);}
  }
  LocalMap m(cfg);
  m.reset(0.3);
  m.insert(makeCloud(cfg, old_pts, SE3()), SE3(), 0);
  m.insert(makeCloud(cfg, young_pts, SE3()), SE3(), 100 * kSec);
  Cloud scan(world.size());
  for (std::size_t i = 0; i < world.size(); i += 3) {scan.push(world[i], 0.0);}
  PointCovariance pc(cfg, scan);
  pc.compute(scan);
  Registration reg(cfg, scan.capacity());
  const TimeNs young_from = 70 * kSec;
  const AlignResult full = reg.align(m, scan, SE3(), 0.3, 3.0, cfg.gate.max, cfg.gicp.coarse_iters);
  ASSERT_TRUE(full.converged);
  const int old_n = reg.countOldInliers(m.fine(), young_from);
  EXPECT_GT(old_n, full.num_inliers / 20);
  EXPECT_NEAR(full.T.translation().x(), 0.10, 0.03);   // anchored to the old content
  const AlignResult young = reg.align(m, scan, SE3(), 0.3, 3.0, cfg.gate.max,
    cfg.gicp.coarse_iters, young_from);
  ASSERT_TRUE(young.converged);
  EXPECT_NEAR(young.T.translation().x(), 0.0, 0.02);   // x stays at the seed
  EXPECT_EQ(reg.countOldInliers(m.fine(), young_from), 0);
  // the gap the guard covers
  EXPECT_GT((young.T.inverse() * full.T).translation().norm(), 0.06);
  // the pipeline's cheap form: fine stage only, started at the full result. x is degenerate
  // for young content, so it is reset to the seed: the same gap, not hidden by the start.
  const AlignResult cheap = reg.align(m, scan, SE3(), 0.3, 3.0, cfg.gate.max, 0, young_from, &full.T);
  ASSERT_TRUE(cheap.converged);
  EXPECT_NEAR(cheap.T.translation().x(), 0.0, 0.02);
  EXPECT_LE(cheap.iterations_fine, young.iterations_fine);
}
