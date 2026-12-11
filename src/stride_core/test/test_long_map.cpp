// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Long map (DECISIONS I53): persistence filter, free-space carving, bounded eviction without
// allocation, the safety gate against stale drift, degeneracy projection, watchdog, blacklist.
#include <gtest/gtest.h>

#include <atomic>
#include <cstdlib>
#include <new>

#include "stride_core/integrity/long_map_gate.hpp"
#include "stride_core/map/local_map.hpp"
#include "stride_core/map/long_map.hpp"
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

Config longConfig()
{
  Config cfg;
  cfg.long_map.enable = true;
  cfg.limits.long_map_capacity = 60000;
  cfg.limits.map_fine_capacity = 100000;
  cfg.limits.map_coarse_capacity = 20000;
  return cfg;
}

/// Cloud (sensor frame) of world points seen from pose T, with S4 covariances.
Cloud makeCloud(const Config & cfg, const std::vector<Vec3> & world, const SE3 & T, int every = 1)
{
  Cloud c(world.size());
  const SE3 Ti = T.inverse();
  for (std::size_t i = 0; i < world.size(); i += static_cast<std::size_t>(every)) {
    c.push(Ti * world[i], 0.0);
  }
  PointCovariance pc(cfg, c);
  pc.compute(c);
  return c;
}

std::vector<Vec3> room(std::mt19937_64 & rng) {return test::roomPoints(12, 8, 3, 0.08, rng, 0.003);}

/// A "train": a 4 x 1 x 2 m box surface inside the room, 1.5 m in front of the +y wall.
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

void fillLongMap(LongMap & lm, const Cloud & c, const SE3 & T, int scans, double dt = 1.0)
{
  for (int k = 0; k < scans; ++k) {
    const TimeNs t = static_cast<TimeNs>(k * dt * kSec) + kSec;
    lm.updateSubmap(t, T, 0.0);
    lm.insert(c, T, t);
  }
}

std::size_t usableCount(const LongMap & lm)
{
  std::size_t n = 0;
  for (std::size_t i = 0; i < lm.size(); ++i) {if (lm.usable(i)) {++n;}}
  return n;
}

}  // namespace

TEST(LongMap, DisabledAllocatesNothingSizeable)
{
  Config cfg;   // default: long_map.enable = false
  LongMap lm(cfg);
  EXPECT_FALSE(lm.enabled());
  EXPECT_EQ(lm.voxels().capacity(), 1u);
}

TEST(LongMap, PersistenceFilterPromotesOnlyRepeatedObservations)
{
  const Config cfg = longConfig();
  std::mt19937_64 rng(1);
  const Cloud c = makeCloud(cfg, room(rng), SE3(), 2);
  LongMap lm(cfg);
  // 4 scans over 3 s: not enough scans (5 needed)
  fillLongMap(lm, c, SE3(), 4);
  EXPECT_EQ(lm.promotedCount(), 0u);
  // 5 scans but within 0.4 s: not enough span (3 s needed)
  LongMap fast(cfg);
  fillLongMap(fast, c, SE3(), 5, 0.1);
  EXPECT_EQ(fast.promotedCount(), 0u);
  // 5 scans over 4 s: promoted
  fillLongMap(lm, c, SE3(), 5);
  EXPECT_GT(lm.promotedCount(), lm.size() / 2);
}

TEST(LongMap, CarvingRemovesAnObjectThatLeft)
{
  const Config cfg = longConfig();
  std::mt19937_64 rng(2);
  auto with_train = room(rng);
  const auto t_pts = train();
  with_train.insert(with_train.end(), t_pts.begin(), t_pts.end());
  const SE3 T(SO3(), Vec3(0.0, -1.5, 1.0));
  LongMap lm(cfg);
  fillLongMap(lm, makeCloud(cfg, with_train, T), T, 6);
  // the train's voxels exist and are usable
  auto train_usable = [&]() {
      int n = 0;
      const auto & m = lm.voxels();
      for (std::size_t i = 0; i < m.size(); ++i) {
        const Vec3 mu = m.voxels[i].mean();
        if (mu.y() > 1.4 && mu.y() < 2.6 && std::abs(mu.x()) < 1.9 && mu.z() > 0.3 && lm.usable(i)) {++n;}
      }
      return n;
    };
  const int before = train_usable();
  ASSERT_GT(before, 20);
  // the train left: rays now reach the wall behind it
  std::mt19937_64 rng2(3);
  const Cloud empty = makeCloud(cfg, room(rng2), T);
  CarveStats st;
  for (int k = 0; k < 40; ++k) {st = lm.carve(empty, T);}   // ~4 s of the empty track
  EXPECT_GT(st.misses, 0);
  EXPECT_LT(train_usable(), before / 3);   // >= 2/3 of the ghost gone after 4 s
  // the room itself survives
  const std::size_t room_usable = usableCount(lm);
  lm.maintain(20 * kSec);
  EXPECT_GT(room_usable, lm.size() / 2);
  EXPECT_LT(train_usable(), before / 3);   // >= 2/3 of the ghost gone after 4 s
}

TEST(LongMap, HorizonAndCapacityEvictWithoutAllocating)
{
  Config cfg = longConfig();
  cfg.limits.long_map_capacity = 3000;
  cfg.long_map.submap_time = 2.0;
  cfg.long_map.horizon = 20.0;
  std::mt19937_64 rng(4);
  const auto world = room(rng);
  LongMap lm(cfg);
  std::vector<Cloud> clouds;
  for (int k = 0; k < 6; ++k) {
    clouds.push_back(makeCloud(cfg, world, SE3(SO3(), Vec3(0.0, 0.0, 0.0)), 3));
  }
  Vec6 xi = Vec6::Zero();
  // warm-up so that every lazily sized buffer is touched
  for (int k = 0; k < 5; ++k) {
    const TimeNs t = k * kSec;
    xi[3] = 0.6 * k;
    lm.updateSubmap(t, expRT(xi), 0.6 * k);
    lm.insert(clouds[static_cast<std::size_t>(k % 6)], expRT(xi), t);
    lm.carve(clouds[static_cast<std::size_t>(k % 6)], expRT(xi));
    lm.maintain(t);
  }
  g_allocs = 0;
  g_count = true;
  for (int k = 5; k < 200; ++k) {
    const TimeNs t = k * kSec;
    xi[3] = 0.6 * k;           // keeps moving into new space: the pool overflows
    lm.updateSubmap(t, expRT(xi), 0.6 * k);
    lm.insert(clouds[static_cast<std::size_t>(k % 6)], expRT(xi), t);
    lm.carve(clouds[static_cast<std::size_t>(k % 6)], expRT(xi));
    lm.maintain(t);
    ASSERT_LE(lm.size(), 3000u);
  }
  g_count = false;
  if (kCountsAllocations) {EXPECT_EQ(g_allocs.load(), 0);}
  // nothing older than the horizon is left
  for (std::size_t i = 0; i < lm.size(); ++i) {
    EXPECT_GE(lm.voxels().infos[i].last_hit, 199 * kSec - 20 * kSec - 2 * kSec);
  }
}

namespace {

struct Fixture
{
  Config cfg;
  std::mt19937_64 rng{5};
  std::vector<Vec3> world;
  LocalMap recent;
  LongMap lm;
  Registration reg;
  LongMapGate gate;

  explicit Fixture(Config c)
  : cfg(c), world(test::roomPoints(12, 8, 3, 0.08, rng, 0.003)), recent(cfg), lm(cfg),
    reg(cfg, 60000), gate(cfg) {}

  /// Recent map: only the -y half of the room (the +y half is known to the long map only).
  void buildRecent()
  {
    std::vector<Vec3> half;
    for (const auto & p : world) {if (p.y() < 0.5) {half.push_back(p);}}
    recent.reset(0.3);
    recent.insert(makeCloud(cfg, half, SE3()), SE3(), 0);
  }
  /// Long map of the whole room as it was mapped with pose error T_err (stale drift).
  void buildLong(const SE3 & T_err)
  {
    std::vector<Vec3> moved;
    for (const auto & p : world) {moved.push_back(T_err * p);}
    fillLongMap(lm, makeCloud(cfg, moved, SE3()), SE3(), 6);
    lm.prepareQuery(0.0);
  }
};

}  // namespace

TEST(LongMapGate, StaleYawIsRejectedNotTrusted)
{
  Config cfg = longConfig();
  cfg.long_map.drift_rot_deg_per_100m = 0.0;   // the model expects no drift: 1.5 deg is wrong
  cfg.long_map.drift_trans_per_100m = 0.0;
  Fixture f(cfg);
  f.buildRecent();
  Vec6 yaw = Vec6::Zero();
  yaw[2] = 1.5 * kDegToRad;
  f.buildLong(expRT(yaw));
  const Cloud scan = makeCloud(cfg, f.world, SE3(), 3);
  const AlignResult a = f.reg.align(f.recent, scan, SE3(), 0.3, 3.0, cfg.gate.max, cfg.gicp.coarse_iters);
  ASSERT_TRUE(a.converged);
  const Mat6 cov_r = registrationCovariance(a.H, a.degeneracy,
    a.sum_weighted_maha / std::max(1, a.num_inliers - 6), cfg);
  const LongAlignResult l = f.reg.alignLong(f.recent, f.lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
  ASSERT_TRUE(l.attempted);
  const LongDecision d = f.gate.decide(l, f.reg, f.lm, a.T, cov_r, a.degeneracy, 0.3, false, SE3());
  // the long map pulled the pose by a large share of the stale yaw ...
  EXPECT_GT(std::abs(d.delta_raw[2]), 0.2 * kDegToRad);
  // ... and the gate refused it (or at most applied a clamped correction the factor covers)
  if (d.status == LongStatus::USED) {
    EXPECT_LE(d.delta_applied.head<3>().norm(), cfg.long_map.max_corr_rot_deg * kDegToRad + 1e-12);
  } else {
    EXPECT_TRUE(d.status == LongStatus::CHI2 || d.status == LongStatus::SUBMAP ||
      d.status == LongStatus::LOW_INLIERS || d.status == LongStatus::NOT_CONVERGED)
      << toString(d.status);
  }
  EXPECT_NE(d.status, LongStatus::USED) << "1.5 deg against a no-drift model must not be used";
}

TEST(LongMapGate, ConsistentLongMapIsUsedWithBoundedCorrection)
{
  Fixture f(longConfig());
  f.buildRecent();
  f.buildLong(SE3());
  const Cloud scan = makeCloud(f.cfg, f.world, SE3(), 3);
  const AlignResult a = f.reg.align(f.recent, scan, SE3(), 0.3, 3.0, f.cfg.gate.max, f.cfg.gicp.coarse_iters);
  ASSERT_TRUE(a.converged);
  const Mat6 cov_r = registrationCovariance(a.H, a.degeneracy,
    a.sum_weighted_maha / std::max(1, a.num_inliers - 6), f.cfg);
  const LongAlignResult l = f.reg.alignLong(f.recent, f.lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
  ASSERT_TRUE(l.attempted);
  const LongDecision d = f.gate.decide(l, f.reg, f.lm, a.T, cov_r, a.degeneracy, 0.3, false, SE3());
  EXPECT_EQ(d.status, LongStatus::USED) << toString(d.status);
  EXPECT_LE(d.delta_applied.tail<3>().norm(), f.cfg.long_map.max_corr_trans + 1e-12);
}

TEST(LongMapGate, NoMotionAlongADegenerateAxis)
{
  Config cfg = longConfig();
  // corridor along x: two walls, floor, ceiling; nothing constrains x
  std::vector<Vec3> corridor;
  for (double x = -20.0; x <= 20.0; x += 0.1) {
    for (double z = 0.0; z <= 3.0; z += 0.1) {
      corridor.emplace_back(x, -1.25, z);
      corridor.emplace_back(x, 1.25, z);
    }
    for (double y = -1.25; y <= 1.25; y += 0.1) {
      corridor.emplace_back(x, y, 0.0);
      corridor.emplace_back(x, y, 3.0);
    }
  }
  LocalMap recent(cfg);
  recent.reset(0.3);
  recent.insert(makeCloud(cfg, corridor, SE3()), SE3(), 0);
  // the long map remembers the corridor shifted 0.2 m along x with a short end wall that the
  // recent map does not have: it would pull along x
  std::vector<Vec3> old = corridor;
  for (double y = -1.25; y <= 1.25; y += 0.1) {
    for (double z = 0.0; z <= 3.0; z += 0.1) {old.emplace_back(8.0, y, z);}
  }
  for (auto & p : old) {p.x() += 0.2;}
  LongMap lm(cfg);
  fillLongMap(lm, makeCloud(cfg, old, SE3()), SE3(), 6);
  lm.prepareQuery(0.0);
  std::vector<Vec3> seen = corridor;
  for (double y = -1.25; y <= 1.25; y += 0.1) {
    for (double z = 0.0; z <= 3.0; z += 0.1) {seen.emplace_back(8.0, y, z);}
  }
  const Cloud scan = makeCloud(cfg, seen, SE3(), 2);
  Registration reg(cfg, 120000);
  const AlignResult a = reg.align(recent, scan, SE3(), 0.3, 3.0, cfg.gate.max, cfg.gicp.coarse_iters);
  ASSERT_GT(a.degeneracy.num_degenerate, 0);
  const Mat6 cov_r = registrationCovariance(a.H, a.degeneracy,
    a.sum_weighted_maha / std::max(1, a.num_inliers - 6), cfg);
  const LongAlignResult l = reg.alignLong(recent, lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
  LongMapGate gate(cfg);
  const LongDecision d = gate.decide(l, reg, lm, a.T, cov_r, a.degeneracy, 0.3, false, SE3());
  EXPECT_LT(std::abs(d.delta_applied[3]), 1e-6) << "applied x " << d.delta_applied[3];
}

TEST(LongMapGate, WatchdogFlushesOnPersistentPullOrFailures)
{
  Config cfg = longConfig();
  {
    LongMapGate gate(cfg);
    LongDecision d;
    d.status = LongStatus::USED;
    d.delta_applied[3] = cfg.long_map.max_corr_trans;   // the same direction every scan
    bool flushed = false;
    for (int k = 0; k < 100 && !flushed; ++k) {flushed = gate.watchdog(d, SO3());}
    EXPECT_TRUE(flushed);
  }
  {
    LongMapGate gate(cfg);
    LongDecision d;
    d.status = LongStatus::USED;
    bool flushed = false;
    for (int k = 0; k < 300 && !flushed; ++k) {
      d.delta_applied[3] = (k % 2 ? 1.0 : -1.0) * cfg.long_map.max_corr_trans;   // jitter
      flushed = gate.watchdog(d, SO3());
    }
    EXPECT_FALSE(flushed);
  }
  {
    LongMapGate gate(cfg);
    LongDecision d;
    d.status = LongStatus::CHI2;
    bool flushed = false;
    for (int k = 0; k < cfg.long_map.watchdog_min_attempts && !flushed; ++k) {
      flushed = gate.watchdog(d, SO3());
    }
    EXPECT_TRUE(flushed);
  }
}

TEST(LongMapGate, CorruptedSubmapIsBlacklistedThenReadmittedWithHysteresis)
{
  Config cfg = longConfig();
  cfg.long_map.blacklist_scans = 3;
  cfg.long_map.readmit_passes = 2;
  Fixture f(cfg);
  f.buildRecent();
  f.buildLong(SE3());
  const std::uint32_t id = f.lm.currentSubmap();
  Vec6 shift = Vec6::Zero();
  shift[3] = 0.25;
  shift[4] = -0.15;
  f.lm.transformSubmap(id, expRT(shift));   // corrupt it on purpose
  const Cloud scan = makeCloud(cfg, f.world, SE3(), 3);
  const AlignResult a = f.reg.align(f.recent, scan, SE3(), 0.3, 3.0, cfg.gate.max, cfg.gicp.coarse_iters);
  const Mat6 cov_r = registrationCovariance(a.H, a.degeneracy,
    a.sum_weighted_maha / std::max(1, a.num_inliers - 6), cfg);
  const LongAlignResult l = f.reg.alignLong(f.recent, f.lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
  ASSERT_TRUE(l.attempted);
  const LongDecision d = f.gate.decide(l, f.reg, f.lm, a.T, cov_r, a.degeneracy, 0.3, false, SE3());
  ASSERT_NE(d.status, LongStatus::USED) << toString(d.status);
  ASSERT_EQ(d.failed_submap, static_cast<int>(id));
  {
    Submap & s = f.lm.submapOf(id);
    EXPECT_TRUE(s.probation);
    EXPECT_EQ(s.blacklist_left, 3);
    EXPECT_EQ(usableCount(f.lm), 0u);
    // still shifted: after the blacklist it fails probation at the accepted pose and stays out
    for (int k = 0; k < 3; ++k) {f.lm.tickBlacklists();}
    f.reg.alignLong(f.recent, f.lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
    f.gate.evaluateProbation(f.reg, f.lm, a.T, 0.3);
    EXPECT_TRUE(s.probation);
    EXPECT_EQ(s.blacklist_left, 3);
    // repaired; it must wait out the blacklist, then pass twice in a row
    f.lm.transformSubmap(id, expRT(shift).inverse());
    for (int k = 0; k < 3; ++k) {f.lm.tickBlacklists();}
    EXPECT_TRUE(s.probation);
    for (int k = 0; k < 2; ++k) {
      f.reg.alignLong(f.recent, f.lm, scan, a.T, 0.3, 3.0, Vec3::Zero());
      f.gate.evaluateProbation(f.reg, f.lm, a.T, 0.3);
    }
    EXPECT_FALSE(s.probation);
    EXPECT_GT(usableCount(f.lm), 0u);
  }
}
