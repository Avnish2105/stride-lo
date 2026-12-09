// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/map/long_map.hpp"

#include <algorithm>
#include <cmath>

namespace stride {

namespace {

constexpr std::uint16_t kCounterMax = 60000;
constexpr int kDecayAt = 1000;      ///< halve hits and misses when their sum exceeds this

void decay(LongVoxel & v)
{
  if (static_cast<int>(v.hits) + static_cast<int>(v.misses) > kDecayAt) {
    v.hits = static_cast<std::uint16_t>(v.hits / 2);
    v.misses = static_cast<std::uint16_t>(v.misses / 2);
  }
}

}  // namespace

LongMap::LongMap(const Config & cfg)
: cfg_(cfg.long_map),
  leaf_(cfg.long_map.voxel),
  map_(cfg.long_map.voxel,
    cfg.long_map.enable ? static_cast<std::size_t>(cfg.limits.long_map_capacity) : 1),
  submaps_(cfg.long_map.enable ? static_cast<std::size_t>(cfg.limits.long_map_submaps) : 1)
{
  map_.voxel_setting.max_points = cfg.long_map.max_pts_voxel;
  map_.set_search_offsets(7);
}

void LongMap::flush()
{
  map_.clear();
  carve_calls_ = 0;
  for (auto & s : submaps_) {s = Submap{};}
  has_current_ = false;
  promoted_ = 0;
  ++flushes_;
}

void LongMap::updateSubmap(TimeNs t, const SE3 & T, double path)
{
  if (has_current_) {
    const Submap & cur = submapOf(current_);
    if (toSec(t - cur.created) < cfg_.submap_time && path - cur.path0 < cfg_.submap_dist) {
      return;
    }
  }
  const std::uint32_t id = next_id_++;
  Submap & slot = submapOf(id);
  if (slot.valid) {
    // The ring wraps: the slot holds the oldest submap still alive. Its voxels (and any marked
    // ones) carry stamps <= its creation stamp.
    map_.remove_stale(slot.created + 1, Vec3::Zero(), 0.0);
    recount();
  }
  slot = Submap{};
  slot.valid = true;
  slot.id = id;
  slot.created = t;
  slot.path0 = path;
  slot.anchor = T;
  current_ = id;
  has_current_ = true;
}

std::size_t LongMap::insert(const Cloud & cloud, const SE3 & T_odom_lidar, TimeNs t)
{
  if (!has_current_) {return 0;}
  const std::size_t n = cloud.size();
  if (map_.size() + n > map_.capacity()) {
    // oldest submaps first (last_hit = submap creation stamp), never allocate
    const std::size_t need = map_.size() + n - map_.capacity() + map_.capacity() / 10;
    map_.evict_lru(std::min(need, map_.size()));
    recount();
  }
  const Eigen::Isometry3d T = toIsometry(T_odom_lidar);
  const TimeNs created = submapOf(current_).created;
  const TimeNs span = fromSec(cfg_.promote_min_span);
  std::size_t dropped = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const Vec4 pt = T * cloud.points[i];
    const std::int64_t idx = map_.insert_voxel(map_.coord_of(pt));
    if (idx < 0) {
      ++dropped;
      continue;
    }
    LongVoxel & v = map_.voxels[static_cast<std::size_t>(idx)];
    if (map_.infos[static_cast<std::size_t>(idx)].last_hit == std::numeric_limits<std::int64_t>::min()) {
      map_.infos[static_cast<std::size_t>(idx)].last_hit = created;
      v.submap = current_;
      v.first_obs = t;
      v.last_obs = t - 1;
    }
    if (v.last_obs != t) {
      v.last_obs = t;
      if (v.obs_scans < kCounterMax) {++v.obs_scans;}
      if (v.hits < kCounterMax) {++v.hits;}
      decay(v);
    }
    v.add(map_.voxel_setting, pt, cloud, i, T);
    if (!v.promoted && v.obs_scans >= cfg_.promote_min_scans && v.last_obs - v.first_obs >= span &&
      !carvedOut(v))
    {
      v.promoted = true;
      ++promoted_;
    }
  }
  return dropped;
}

bool LongMap::carvedOut(const LongVoxel & v) const
{
  return v.misses >= cfg_.min_misses &&
         static_cast<double>(v.misses) > cfg_.miss_ratio * static_cast<double>(v.hits);
}

CarveStats LongMap::carve(const Cloud & cloud, const SE3 & T_odom_lidar)
{
  CarveStats st;
  const std::size_t n = cloud.size();
  if (cfg_.carve_rays <= 0 || n == 0 || map_.size() == 0) {return st;}
  const std::size_t stride =
    std::max<std::size_t>(1, n / static_cast<std::size_t>(cfg_.carve_rays));
  const Vec3 & o = T_odom_lidar.translation();
  const double inv = 1.0 / leaf_;
  // successive scans use different rays (deterministic phase), so a region is covered densely
  const std::size_t phase = carve_calls_++ % stride;
  for (std::size_t i = phase; i < n; i += stride) {
    const Vec3 p = T_odom_lidar * cloud.points[i].head<3>();
    const Vec3 d = p - o;
    const double range = d.norm();
    if (range < 1e-3) {continue;}
    const Vec3 u = d / range;
    const double len = std::min(cfg_.carve_max_range,
      range - cfg_.carve_margin_voxels * leaf_ - cfg_.carve_margin_range * range);
    if (len <= 0.0) {continue;}
    ++st.rays;
    // Amanatides-Woo traversal of the cells of the segment [o, o + len u]
    Eigen::Vector3i c(static_cast<int>(std::floor(o.x() * inv)),
      static_cast<int>(std::floor(o.y() * inv)), static_cast<int>(std::floor(o.z() * inv)));
    Eigen::Vector3i step;
    Vec3 t_max, t_delta;
    for (int k = 0; k < 3; ++k) {
      if (u[k] > 1e-12) {
        step[k] = 1;
        t_max[k] = ((c[k] + 1) * leaf_ - o[k]) / u[k];
        t_delta[k] = leaf_ / u[k];
      } else if (u[k] < -1e-12) {
        step[k] = -1;
        t_max[k] = (c[k] * leaf_ - o[k]) / u[k];
        t_delta[k] = -leaf_ / u[k];
      } else {
        step[k] = 0;
        t_max[k] = std::numeric_limits<double>::infinity();
        t_delta[k] = std::numeric_limits<double>::infinity();
      }
    }
    bool conflict = false;
    const int max_steps = static_cast<int>(3.0 * len * inv) + 3;
    for (int s = 0; s < max_steps; ++s) {
      const std::int64_t idx = map_.find(c);
      if (idx >= 0) {
        LongVoxel & v = map_.voxels[static_cast<std::size_t>(idx)];
        if (v.count > 0) {
          // a miss only if the ray passes close to the voxel's mean and is not grazing its
          // surface (a ray skimming the ground inside a ground cell says nothing)
          const Vec3 m = v.mean() - o;
          const double along = m.dot(u);
          const double perp2 = (m - along * u).squaredNorm();
          const bool grazing = v.normalConsistency() >= 0.5 && std::abs(v.normal().dot(u)) < 0.3;
          if (along > 0.0 && along < len && perp2 < 0.25 * leaf_ * leaf_ && !grazing) {
            if (usable(static_cast<std::size_t>(idx))) {conflict = true;}
            if (v.misses < kCounterMax) {++v.misses;}
            decay(v);
            ++st.misses;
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
    if (conflict) {++st.conflict_rays;}
  }
  return st;
}

void LongMap::maintain(TimeNs now)
{
  const TimeNs cand = fromSec(cfg_.candidate_ttl);
  for (std::size_t i = 0; i < map_.size(); ++i) {
    const LongVoxel & v = map_.voxels[i];
    const bool stale_candidate = !v.promoted && now - v.last_obs > cand;
    const bool carved = v.misses >= cfg_.min_misses &&
      static_cast<double>(v.misses) >= cfg_.remove_ratio * static_cast<double>(v.hits);
    if (stale_candidate || carved) {map_.infos[i].last_hit = kRemove;}
  }
  const TimeNs min_stamp = now - fromSec(cfg_.horizon);
  map_.remove_stale(min_stamp, Vec3::Zero(), 0.0);
  for (auto & s : submaps_) {
    if (s.valid && s.created < min_stamp && !(has_current_ && s.id == current_)) {s.valid = false;}
  }
  recount();
}

void LongMap::recount()
{
  std::size_t c = 0;
  for (std::size_t i = 0; i < map_.size(); ++i) {
    if (map_.voxels[i].promoted) {++c;}
  }
  promoted_ = c;
}

void LongMap::prepareQuery(double path)
{
  const double kr = cfg_.drift_rot_deg_per_100m * kDegToRad / 100.0;
  const double kt = cfg_.drift_trans_per_100m / 100.0;
  for (auto & s : submaps_) {
    if (!s.valid) {continue;}
    const double d = std::max(0.0, path - s.path0);
    s.var_t = (kt * d) * (kt * d);
    s.var_r = (kr * d) * (kr * d);
  }
}

bool LongMap::usable(std::size_t idx) const
{
  const LongVoxel & v = map_.voxels[idx];
  if (!v.promoted || carvedOut(v)) {return false;}
  const Submap & s = submapOf(v.submap);
  return s.valid && s.id == v.submap && s.blacklist_left == 0 && !s.probation;
}

bool LongMap::evaluable(std::size_t idx) const
{
  const LongVoxel & v = map_.voxels[idx];
  if (!v.promoted || carvedOut(v)) {return false;}
  const Submap & s = submapOf(v.submap);
  return s.valid && s.id == v.submap && s.blacklist_left == 0;
}

double LongMap::extraVariance(std::size_t idx, const Vec3 & position) const
{
  const LongVoxel & v = map_.voxels[idx];
  const Submap & s = submapOf(v.submap);
  return s.var_t + s.var_r * (v.mean() - position).squaredNorm();
}

void LongMap::tickBlacklists()
{
  for (auto & s : submaps_) {
    if (s.valid && s.blacklist_left > 0) {--s.blacklist_left;}
  }
}

void LongMap::transformSubmap(std::uint32_t id, const SE3 & T)
{
  const Mat3 R = T.so3().matrix();
  const Vec3 & t = T.translation();
  for (std::size_t i = 0; i < map_.size(); ++i) {
    LongVoxel & v = map_.voxels[i];
    if (v.submap != id || v.count == 0) {continue;}
    const double c = static_cast<double>(v.count);
    v.sum_pt = R * v.sum_pt + c * t;
    v.sum_cov = R * v.sum_cov * R.transpose();
    v.sum_normal = (R.cast<float>() * v.sum_normal);
  }
}

}  // namespace stride
