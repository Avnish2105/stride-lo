// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Long map: the second, long-lived map tier (docs/long_map.md, DECISIONS I53). Opt-in
// (long_map.enable). One fixed-capacity voxel map at a fixed leaf plus a ring of submap
// records. Only clean scans are inserted; a voxel is matched only after the persistence filter
// promotes it; free-space ray carving marks and removes voxels of objects that moved; each
// voxel's noise grows with the path driven since its submap was built.
//
// Bookkeeping trick: a voxel's FixedVoxelInfo::last_hit holds the creation stamp of its submap
// (constant), so remove_stale(now - horizon) drops expired submaps and evict_lru() evicts the
// oldest submaps first when the pool is full. Voxels to delete early are marked with kRemove.
// Nothing allocates after construction; iteration follows the dense order (deterministic).
#pragma once

#include <cstdint>
#include <limits>
#include <vector>

#include "stride_core/config/config.hpp"
#include "stride_core/map/map_voxel.hpp"
#include "stride_core/third_party/small_gicp_check.hpp"

namespace stride {

struct LongVoxel
{
  struct Setting
  {
    int max_points = 20;
  };

  Vec3 sum_pt{Vec3::Zero()};
  Mat3 sum_cov{Mat3::Zero()};
  Eigen::Vector3f sum_normal{Eigen::Vector3f::Zero()};
  std::uint32_t count{0};
  TimeNs first_obs{0};          ///< first scan stamp that observed it
  TimeNs last_obs{0};           ///< last scan stamp that observed it
  std::uint32_t submap{0};      ///< id of the submap that created it
  std::uint16_t hits{0};        ///< scans that observed it (decays with misses)
  std::uint16_t misses{0};      ///< free-space rays that passed through it
  std::uint16_t obs_scans{0};   ///< scans that observed it (saturating; persistence filter)
  bool promoted{false};

  void add(const Setting & s, const Vec4 & pt, const Cloud & cloud, std::size_t i,
    const Eigen::Isometry3d & T)
  {
    if (count >= static_cast<std::uint32_t>(s.max_points)) {return;}
    const Mat3 R = T.linear();
    sum_pt += pt.head<3>();
    sum_cov += R * cloud.covs[i] * R.transpose();
    sum_normal += (R * cloud.normals[i]).cast<float>();
    ++count;
  }
  void finalize() {}

  Vec3 mean() const {return count ? Vec3(sum_pt / static_cast<double>(count)) : Vec3::Zero();}
  Mat3 cov() const {return count ? Mat3(sum_cov / static_cast<double>(count)) : Mat3::Identity();}
  double normalConsistency() const
  {
    return count ? static_cast<double>(sum_normal.norm()) / static_cast<double>(count) : 0.0;
  }
  Vec3 normal() const
  {
    const float n = sum_normal.norm();
    return n > 1e-9f ? Vec3((sum_normal / n).cast<double>()) : Vec3::Zero();
  }
};

}  // namespace stride

namespace small_gicp::traits {

template<>
struct Traits<stride::LongVoxel>
{
  static std::size_t size(const stride::LongVoxel &) {return 1;}
  static bool has_points(const stride::LongVoxel &) {return true;}
  static bool has_covs(const stride::LongVoxel &) {return true;}
  static Eigen::Vector4d point(const stride::LongVoxel & v, std::size_t)
  {
    const Eigen::Vector3d m = v.mean();
    return Eigen::Vector4d(m.x(), m.y(), m.z(), 1.0);
  }
  static Eigen::Matrix4d cov(const stride::LongVoxel & v, std::size_t)
  {
    Eigen::Matrix4d m = Eigen::Matrix4d::Zero();
    m.block<3, 3>(0, 0) = v.cov();
    return m;
  }
  template<typename Result>
  static void knn_search(const stride::LongVoxel & v, const Eigen::Vector4d & pt, Result & result)
  {
    if (v.count == 0) {return;}
    result.push(0, (v.mean() - pt.head<3>()).squaredNorm());
  }
};

}  // namespace small_gicp::traits

namespace stride {

using LongVoxelMap = small_gicp::FixedIncrementalVoxelMap<LongVoxel>;

/// One submap record (ring slot = id % size).
struct Submap
{
  bool valid{false};
  std::uint32_t id{0};
  TimeNs created{0};
  double path0{0.0};            ///< path length when it was opened [m]
  SE3 anchor;                   ///< pose when it was opened (internal LO frame)
  int blacklist_left{0};        ///< scans it stays disabled
  int passes{0};                ///< consecutive passes while blacklisted / probation
  bool probation{false};        ///< blacklisted, waiting for readmit_passes passes
  std::uint64_t used{0}, failed{0};
  // per-scan scratch (residual statistics of its long correspondences)
  int n{0}, inl{0};
  double sum_r{0.0}, sum_r2{0.0};
  double var_t{0.0}, var_r{0.0};  ///< drift variance of this scan's query [m^2], [rad^2]
};

struct CarveStats
{
  int rays{0};
  int conflict_rays{0};         ///< rays that crossed at least one usable voxel
  int misses{0};
};

class LongMap
{
public:
  explicit LongMap(const Config & cfg);

  bool enabled() const {return cfg_.enable;}
  /// Drop every voxel and submap (keeps the memory).
  void flush();
  std::uint64_t flushes() const {return flushes_;}

  /// Open a new submap when the current one is older than submap_time or longer than
  /// submap_dist. path: total path length driven so far [m].
  void updateSubmap(TimeNs t, const SE3 & T, double path);

  /// Add a clean scan (LiDAR frame at its reference time t, pose T). Returns dropped points.
  std::size_t insert(const Cloud & cloud, const SE3 & T, TimeNs t);
  /// Free-space carving with up to carve_rays rays of the scan.
  CarveStats carve(const Cloud & cloud, const SE3 & T);
  /// Horizon, removal of carved voxels and of stale candidates (call about once per second).
  void maintain(TimeNs now);

  /// Per-scan query preparation: drift variance of every submap at the current position.
  void prepareQuery(double path);
  /// Matchable: promoted, not carved, submap valid and not blacklisted.
  bool usable(std::size_t idx) const;
  /// usable() or on probation (readmission evaluation only, never in the cost).
  bool evaluable(std::size_t idx) const;
  /// Extra isotropic variance [m^2] of voxel idx seen from `position` (age-aware noise).
  double extraVariance(std::size_t idx, const Vec3 & position) const;

  const LongVoxelMap & voxels() const {return map_;}
  std::size_t size() const {return map_.size();}
  std::size_t promotedCount() const {return promoted_;}
  Submap & submapOf(std::uint32_t id) {return submaps_[id % submaps_.size()];}
  const Submap & submapOf(std::uint32_t id) const {return submaps_[id % submaps_.size()];}
  std::vector<Submap> & submaps() {return submaps_;}
  bool hasSubmap() const {return has_current_;}
  std::uint32_t currentSubmap() const {return current_;}
  /// Called once per scan: count down blacklists.
  void tickBlacklists();
  /// Test hook: rigidly move every voxel of one submap (corrupt it on purpose).
  void transformSubmap(std::uint32_t id, const SE3 & T);

private:
  bool carvedOut(const LongVoxel & v) const;
  void recount();

  Config::LongMap cfg_;
  double leaf_;
  LongVoxelMap map_;
  std::vector<Submap> submaps_;
  bool has_current_{false};
  std::uint32_t current_{0};
  std::uint32_t next_id_{0};
  std::uint64_t flushes_{0};
  std::size_t promoted_{0};
  std::size_t carve_calls_{0};
  static constexpr std::int64_t kRemove = std::numeric_limits<std::int64_t>::min() + 1;
};

}  // namespace stride
