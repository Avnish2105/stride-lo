// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/map/local_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace stride {

LocalMap::LocalMap(const Config & cfg)
: cfg_(cfg.map),
  map_ratio_(cfg.voxel.map_ratio),
  coarse_ratio_(cfg.voxel.coarse_ratio),
  rebin_threshold_(cfg.voxel.rebin_threshold),
  v_(std::clamp(cfg.voxel.initial, cfg.voxel.base_min, cfg.voxel.base_max)),
  fine_(cfg.voxel.map_ratio * v_, static_cast<std::size_t>(cfg.limits.map_fine_capacity)),
  coarse_(cfg.voxel.coarse_ratio * v_, static_cast<std::size_t>(cfg.limits.map_coarse_capacity)),
  scratch_info_(static_cast<std::size_t>(std::max(cfg.limits.map_fine_capacity,
    cfg.limits.map_coarse_capacity))),
  scratch_vox_(scratch_info_.size())
{
  fine_.voxel_setting.max_points = cfg.map.max_pts_voxel;
  coarse_.voxel_setting.max_points = cfg.map.max_pts_voxel;
  fine_.set_search_offsets(cfg.gicp.fine_search);
  coarse_.set_search_offsets(cfg.gicp.coarse_search);
}

void LocalMap::reset(double v)
{
  v_ = v;
  fine_.reset(map_ratio_ * v);
  coarse_.reset(coarse_ratio_ * v);
}

bool LocalMap::needsRebin(double v) const
{
  // persistent: fixed voxel size (re-binning a large map is a spike and blurs old geometry)
  if (cfg_.persistent && fine_.size() >= static_cast<std::size_t>(cfg_.rebin_max_voxels)) {
    return false;   // large persistent map: fixed voxel size (a re-bin would be a long stall)
  }
  return std::abs(v - v_) > rebin_threshold_ * v_;
}

void LocalMap::rebinLevel(VoxelMap & map, double leaf)
{
  const std::size_t n = map.size();
  std::copy(map.infos.begin(), map.infos.begin() + static_cast<std::ptrdiff_t>(n), scratch_info_.begin());
  std::copy(map.voxels.begin(), map.voxels.begin() + static_cast<std::ptrdiff_t>(n), scratch_vox_.begin());
  map.reset(leaf);
  const int cap = map.voxel_setting.max_points;
  for (std::size_t i = 0; i < n; ++i) {
    const MapVoxel & old = scratch_vox_[i];
    if (old.count == 0) {continue;}
    const Vec3 m = old.mean();
    const Eigen::Vector3i c = map.coord_of(Vec4(m.x(), m.y(), m.z(), 1.0));
    const std::int64_t idx = map.insert_voxel(c);
    if (idx < 0) {continue;}
    map.voxels[idx].merge(old, cap);
    map.infos[idx].last_hit = std::max(map.infos[idx].last_hit, scratch_info_[i].last_hit);
    map.finalize_voxel(static_cast<std::size_t>(idx));
  }
}

void LocalMap::rebin(double v)
{
  rebinLevel(fine_, map_ratio_ * v);
  rebinLevel(coarse_, coarse_ratio_ * v);
  v_ = v;
  ++rebins_;
}

void LocalMap::makeRoom(VoxelMap & map, std::size_t n, const Vec3 & center)
{
  if (map.size() + n <= map.capacity()) {return;}
  // farthest first (an LRU would drop exactly the places a revisit needs); same slack as the
  // pool's own eviction, so that never runs
  const std::size_t need = map.size() + n - map.capacity() + map.capacity() / 10;
  const double leaf = map.leaf_size();
  map.evict_lowest(std::min(need, map.size()), [&](std::size_t i) {
      const Vec3 c = (map.infos[i].coord.cast<double>() + Vec3::Constant(0.5)) * leaf;
      return -static_cast<std::int64_t>(std::llround((c - center).squaredNorm() * 1e4));
    });
}

std::size_t LocalMap::insert(const Cloud & cloud, const SE3 & T_odom_lidar, TimeNs stamp)
{
  const Eigen::Isometry3d T = toIsometry(T_odom_lidar);
  if (cfg_.persistent) {
    makeRoom(fine_, cloud.size(), T_odom_lidar.translation());
    makeRoom(coarse_, cloud.size(), T_odom_lidar.translation());
  }
  std::size_t dropped = fine_.insert(cloud, T, stamp);
  dropped += coarse_.insert(cloud, T, stamp);
  return dropped;
}

void LocalMap::touch(const Cloud & cloud, const SE3 & T_odom_lidar, TimeNs stamp)
{
  const Eigen::Isometry3d T = toIsometry(T_odom_lidar);
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const Vec4 p = T * cloud.points[i];
    const std::int64_t f = fine_.find(fine_.coord_of(p));
    if (f >= 0) {fine_.infos[f].last_hit = std::max(fine_.infos[f].last_hit, stamp);}
    const std::int64_t c = coarse_.find(coarse_.coord_of(p));
    if (c >= 0) {coarse_.infos[c].last_hit = std::max(coarse_.infos[c].last_hit, stamp);}
  }
}

std::size_t LocalMap::removeStale(TimeNs now, const Vec3 & center)
{
  const TimeNs min_stamp = now - fromSec(cfg_.ttl);
  if (cfg_.persistent) {
    return removeLevel(fine_, min_stamp, center) + removeLevel(coarse_, min_stamp, center);
  }
  return fine_.remove_stale(min_stamp, center, cfg_.radius) +
         coarse_.remove_stale(min_stamp, center, cfg_.radius);
}

bool LocalMap::confirmed(const MapVoxel & v) const
{
  return v.obs >= cfg_.confirm_scans && toSec(v.last_obs - v.first_obs) >= cfg_.confirm_span &&
         !carved(v);
}

bool LocalMap::carved(const MapVoxel & v) const
{
  return v.misses >= cfg_.carve_min_misses && v.misses > v.obs;
}

std::size_t LocalMap::removeLevel(VoxelMap & map, TimeNs min_stamp, const Vec3 & center)
{
  const double leaf = map.leaf_size();
  const double h = cfg_.cube_half;
  return map.remove_if([&](std::size_t i) {
      const MapVoxel & v = map.voxels[i];
      // young content is handled exactly as in the recent map; past the time-to-live only
      // confirmed static, not carved content stays
      if (map.infos[i].last_hit < min_stamp && !confirmed(v)) {return true;}
      const Vec3 c = (map.infos[i].coord.cast<double>() + Vec3::Constant(0.5)) * leaf;
      return ((c - center).cwiseAbs().array() > h).any();
    });
}

std::size_t LocalMap::countOld(TimeNs now) const
{
  if (!cfg_.persistent) {return 0;}
  const TimeNs min_stamp = now - fromSec(cfg_.ttl);
  std::size_t n = 0;
  for (std::size_t i = 0; i < fine_.size(); ++i) {
    if (fine_.infos[i].last_hit < min_stamp) {++n;}
  }
  return n;
}

void LocalMap::observeLevel(VoxelMap & map, const Cloud & cloud, const Eigen::Isometry3d & T,
  TimeNs stamp)
{
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const std::int64_t k = map.find(map.coord_of(T * cloud.points[i]));
    if (k < 0) {continue;}
    MapVoxel & v = map.voxels[static_cast<std::size_t>(k)];
    if (v.obs > 0 && v.last_obs == stamp) {continue;}
    if (v.obs == 0) {v.first_obs = stamp;}
    v.last_obs = stamp;
    if (v.obs < 0xFFFF) {++v.obs;}
  }
}

void LocalMap::observe(const Cloud & cloud, const SE3 & T_odom_lidar, TimeNs stamp)
{
  if (!cfg_.persistent) {return;}
  if (has_observed_ && stamp - last_observe_ < fromSec(cfg_.observe_period)) {return;}
  has_observed_ = true;
  last_observe_ = stamp;
  const Eigen::Isometry3d T = toIsometry(T_odom_lidar);
  observeLevel(fine_, cloud, T, stamp);
  observeLevel(coarse_, cloud, T, stamp);
}

std::size_t LocalMap::carveLevel(VoxelMap & map, const Cloud & cloud, const SE3 & T_odom_lidar,
  std::size_t phase)
{
  const std::size_t n = cloud.size();
  const std::size_t stride = std::max<std::size_t>(1, n / static_cast<std::size_t>(cfg_.carve_rays));
  const double leaf = map.leaf_size();
  const double inv = 1.0 / leaf;
  const Vec3 & o = T_odom_lidar.translation();
  std::size_t misses = 0;
  for (std::size_t i = phase % stride; i < n; i += stride) {
    const Vec3 p = T_odom_lidar * cloud.points[i].head<3>();
    const Vec3 d = p - o;
    const double range = d.norm();
    if (range < 1e-3) {continue;}
    const Vec3 u = d / range;
    const double len = std::min(cfg_.carve_max_range,
      range - cfg_.carve_margin_voxels * leaf - cfg_.carve_margin_range * range);
    if (len <= 0.0) {continue;}
    // Amanatides-Woo traversal of the cells of the segment [o, o + len u]
    Eigen::Vector3i c(static_cast<int>(std::floor(o.x() * inv)),
      static_cast<int>(std::floor(o.y() * inv)), static_cast<int>(std::floor(o.z() * inv)));
    Eigen::Vector3i step;
    Vec3 t_max, t_delta;
    for (int k = 0; k < 3; ++k) {
      if (u[k] > 1e-12) {
        step[k] = 1;
        t_max[k] = ((c[k] + 1) * leaf - o[k]) / u[k];
        t_delta[k] = leaf / u[k];
      } else if (u[k] < -1e-12) {
        step[k] = -1;
        t_max[k] = (c[k] * leaf - o[k]) / u[k];
        t_delta[k] = -leaf / u[k];
      } else {
        step[k] = 0;
        t_max[k] = std::numeric_limits<double>::infinity();
        t_delta[k] = std::numeric_limits<double>::infinity();
      }
    }
    const int max_steps = static_cast<int>(3.0 * len * inv) + 3;
    for (int s = 0; s < max_steps; ++s) {
      const std::int64_t idx = map.find(c);
      if (idx >= 0) {
        MapVoxel & v = map.voxels[static_cast<std::size_t>(idx)];
        if (v.count > 0) {
          // a miss only if the ray passes close to the voxel's mean and does not graze its
          // surface (a ray skimming the ground inside a ground cell says nothing)
          const Vec3 m = v.mean() - o;
          const double along = m.dot(u);
          const double perp2 = (m - along * u).squaredNorm();
          const bool grazing = v.normalConsistency() >= 0.5 && std::abs(v.normal().dot(u)) < 0.3;
          if (along > 0.0 && along < len && perp2 < 0.25 * leaf * leaf && !grazing) {
            if (v.misses < 0xFFFF) {++v.misses;}
            ++misses;
          }
        }
      }
      int k = 0;
      if (t_max[1] < t_max[k]) {k = 1;}
      if (t_max[2] < t_max[k]) {k = 2;}
      if (t_max[k] > len) {break;}
      c[k] += step[k];
      t_max[k] += t_delta[k];
    }
  }
  return misses;
}

std::size_t LocalMap::carve(const Cloud & cloud, const SE3 & T_odom_lidar)
{
  if (!cfg_.persistent || cfg_.carve_rays <= 0 || cloud.size() == 0) {return 0;}
  // successive scans use different rays (deterministic phase): a region is covered densely
  const std::size_t phase = carve_calls_++;
  return carveLevel(fine_, cloud, T_odom_lidar, phase) +
         carveLevel(coarse_, cloud, T_odom_lidar, phase);
}

std::size_t LocalMap::exportFine(std::vector<Vec3> & out, std::size_t max_points) const
{
  const std::size_t n = fine_.size();
  const std::size_t stride = std::max<std::size_t>(1, (n + max_points - 1) / std::max<std::size_t>(max_points, 1));
  std::size_t k = 0;
  for (std::size_t i = 0; i < n && k < out.size(); i += stride) {
    out[k++] = fine_.voxels[i].mean();
  }
  return k;
}

}  // namespace stride
