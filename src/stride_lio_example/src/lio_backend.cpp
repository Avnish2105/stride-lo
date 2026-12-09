// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_lio_example/lio_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <utility>

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace stride_lio {

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

namespace {

std::int64_t toNs(double s) {return static_cast<std::int64_t>(std::llround(s * 1e9));}

bool finite(const gtsam::Pose3 & T)
{
  return T.translation().allFinite() && T.rotation().matrix().allFinite();
}

/// Pose prior with roll/pitch/yaw sigmas in the WORLD frame (tangent is body-frame: rotate).
gtsam::SharedNoiseModel worldPosePrior(const gtsam::Rot3 & R, double s_tilt, double s_yaw, double s_pos)
{
  const gtsam::Matrix3 Rm = R.matrix();
  gtsam::Matrix6 C = gtsam::Matrix6::Zero();
  C.topLeftCorner<3, 3>() = Rm.transpose() *
    gtsam::Vector3(s_tilt * s_tilt, s_tilt * s_tilt, s_yaw * s_yaw).asDiagonal() * Rm;
  C.bottomRightCorner<3, 3>() = gtsam::Matrix3::Identity() * s_pos * s_pos;
  C = 0.5 * (C + C.transpose());
  return gtsam::noiseModel::Gaussian::Covariance(C);
}

gtsam::SharedNoiseModel biasPrior(const Params & p)
{
  gtsam::Vector6 s;
  s << gtsam::Vector3::Constant(p.prior_sigma_acc_bias), gtsam::Vector3::Constant(p.prior_sigma_gyro_bias);
  return gtsam::noiseModel::Diagonal::Sigmas(s);
}

std::string firstLine(const std::string & s)
{
  const auto b = s.find_first_not_of('\n');
  if (b == std::string::npos) {return s;}
  const auto e = s.find('\n', b);
  return s.substr(b, e == std::string::npos ? std::string::npos : e - b);
}

}  // namespace

std::optional<Robust> robustFromString(const std::string & s)
{
  if (s == "none") {return Robust::NONE;}
  if (s == "huber") {return Robust::HUBER;}
  if (s == "cauchy") {return Robust::CAUCHY;}
  return std::nullopt;
}

const char * toString(Robust r)
{
  switch (r) {
    case Robust::NONE: return "none";
    case Robust::HUBER: return "huber";
    case Robust::CAUCHY: return "cauchy";
  }
  return "?";
}

LioBackend::LioBackend(const Params & p, const gtsam::Pose3 & imu_T_base)
: p_(p), imu_T_base_(imu_T_base)
{
  imu_params_ = gtsam::PreintegrationCombinedParams::MakeSharedU(p_.gravity);
  imu_params_->setAccelerometerCovariance(gtsam::I_3x3 * p_.acc_noise * p_.acc_noise);
  imu_params_->setGyroscopeCovariance(gtsam::I_3x3 * p_.gyro_noise * p_.gyro_noise);
  imu_params_->setIntegrationCovariance(gtsam::I_3x3 * p_.integration_cov);
  imu_params_->setBiasAccCovariance(gtsam::I_3x3 * p_.acc_bias_rw * p_.acc_bias_rw);
  imu_params_->setBiasOmegaCovariance(gtsam::I_3x3 * p_.gyro_bias_rw * p_.gyro_bias_rw);
}

// ------------------------------------------------------------------------------------ inputs

void LioBackend::addImu(std::int64_t t_raw_ns, const gtsam::Vector3 & acc, const gtsam::Vector3 & gyro)
{
  const std::int64_t t = t_raw_ns + toNs(p_.imu_time_offset);
  if ((!imu_.empty() && t <= imu_.back().t) || !acc.allFinite() || !gyro.allFinite()) {
    ++stats_.imu_rejected;
    return;
  }
  ++stats_.imu;
  imu_.push_back({t, acc, gyro});
  // keep what preintegration from the newest node and the init window can still need
  std::int64_t keep = t - toNs(std::max(3.0, p_.init_window + 2.0));
  if (!nodes_.empty()) {keep = std::min(keep, nodes_.back().t - toNs(0.1));}
  while (imu_.size() > 2 && imu_[1].t < keep) {imu_.pop_front();}
  createNodes();
}

void LioBackend::addNodeRequest(std::int64_t t_ns)
{
  ++stats_.node_requests;
  if (t_ns <= last_request_) {
    ++stats_.requests_rejected;
    return;
  }
  last_request_ = t_ns;
  requests_.push_back(t_ns);
  createNodes();
}

void LioBackend::addLoFactor(const stride_msgs::msg::LoFactor & f)
{
  ++stats_.lo_received;
  const auto decision = tracker_.observe(f);
  stats_.chain_breaks = tracker_.breaks();
  if (decision == stride_gtsam::ChainTracker::Decision::STALE) {
    ++stats_.lo_drop_stale;
    return;
  }
  if (decision == stride_gtsam::ChainTracker::Decision::OUT_OF_ORDER) {
    ++stats_.lo_drop_out_of_order;
    return;
  }
  if (f.health == stride_msgs::msg::LoFactor::HEALTH_LOW_CONFIDENCE && !p_.accept_low_confidence) {
    ++stats_.lo_drop_low_confidence;
    return;
  }
  const std::int64_t tj = stride_gtsam::stampNs(f.stamp_j);
  if (findNode(tj)) {
    processFactor(f);
  } else if (nodes_.empty() || tj > nodes_.back().t) {
    pending_.push_back(f);   // its end node is requested but not covered by the IMU yet
  } else {
    ++stats_.lo_drop_unmatched;
  }
}

void LioBackend::addLegOdom(std::int64_t t_ns, const gtsam::Pose3 & T_odom_base)
{
  ++stats_.leg_received;
  if (!p_.use_legs || !finite(T_odom_base)) {return;}
  if (!legs_.empty() && t_ns <= legs_.back().first) {return;}
  legs_.emplace_back(t_ns, T_odom_base);
  processLegs();
  std::int64_t keep = t_ns - toNs(p_.lag + 2.0);
  while (legs_.size() > 2 && legs_[1].first < keep) {legs_.pop_front();}
}

// ------------------------------------------------------------------------------------- nodes

void LioBackend::createNodes()
{
  while (!requests_.empty() && !imu_.empty() && imu_.back().t >= requests_.front()) {
    const std::int64_t t = requests_.front();
    requests_.pop_front();
    createNode(t);
  }
}

void LioBackend::createNode(std::int64_t t)
{
  Node n;
  n.t = t;
  n.idx = next_idx_++;
  ++stats_.nodes;
  if (!have_origin_) {
    t_origin_ = t;
    have_origin_ = true;
  }
  nodes_.push_back(n);
  if (initialized_) {
    stageNode(nodes_.size() - 1);
    if (p_.use_legs && nodes_.size() >= 2) {
      pending_legs_.emplace_back(nodes_[nodes_.size() - 2].idx, n.idx);
    }
  }

  // factors that waited for this node; those for a node that never came are unmatched
  const std::int64_t tol = toNs(p_.node_match_tol);
  std::deque<stride_msgs::msg::LoFactor> keep;
  std::vector<stride_msgs::msg::LoFactor> ready;
  for (auto & f : pending_) {
    const std::int64_t tj = stride_gtsam::stampNs(f.stamp_j);
    if (std::llabs(tj - t) <= tol) {
      ready.push_back(std::move(f));
    } else if (tj < t) {
      ++stats_.lo_drop_unmatched;
    } else {
      keep.push_back(std::move(f));
    }
  }
  pending_.swap(keep);
  for (const auto & f : ready) {processFactor(f);}

  if (p_.use_legs) {processLegs();}

  // a node that got no LoFactor by the time `causal_wait_nodes` newer nodes exist goes out
  // IMU-only (it needs to be in the solved graph first)
  if (initialized_ && !nodes_.empty()) {
    const std::uint64_t newest = nodes_.back().idx;
    const std::uint64_t wait = static_cast<std::uint64_t>(std::max(0, p_.causal_wait_nodes));
    if (newest >= wait) {
      const std::uint64_t limit = newest - wait;
      bool due = false;
      for (const auto & m : nodes_) {
        if (m.idx > limit) {break;}
        if (inGraph(m) && !m.causal_done) {due = true; break;}
      }
      if (due && update()) {emitCausalUpTo(limit);}
    }
  }
  pruneNodes();
}

void LioBackend::stageNode(std::size_t pos)
{
  if (pos == 0 || !inGraph(nodes_[pos - 1])) {return;}   // cannot happen after init (contiguous)
  Node & k = nodes_[pos];
  const Node & prev = nodes_[pos - 1];
  const State & sp = cache_.at(prev.idx);
  const auto pim = preintegrate(prev.t, k.t, sp.bias);
  const gtsam::NavState pred = pim.predict(gtsam::NavState(sp.pose, sp.vel), sp.bias);
  staged_graph_.emplace_shared<gtsam::CombinedImuFactor>(X(prev.idx), V(prev.idx), X(k.idx), V(k.idx),
    B(prev.idx), B(k.idx), pim);
  staged_values_.insert(X(k.idx), pred.pose());
  staged_values_.insert(V(k.idx), pred.v());
  staged_values_.insert(B(k.idx), sp.bias);
  const double kt = keyTime(k.t);
  staged_ts_[X(k.idx)] = kt;
  staged_ts_[V(k.idx)] = kt;
  staged_ts_[B(k.idx)] = kt;
  cache_[k.idx] = State{pred.pose(), pred.v(), sp.bias};
  k.state = NodeState::STAGED;
  ++stats_.nodes_in_graph;
}

gtsam::PreintegratedCombinedMeasurements LioBackend::preintegrate(std::int64_t ta, std::int64_t tb,
  const gtsam::imuBias::ConstantBias & bias)
{
  gtsam::PreintegratedCombinedMeasurements pim(imu_params_, bias);
  if (imu_.empty() || tb <= ta) {return pim;}
  // last sample at or before ta (or the first one if the buffer starts later: held)
  auto it = std::upper_bound(imu_.begin(), imu_.end(), ta,
      [](std::int64_t t, const ImuSample & s) {return t < s.t;});
  std::size_t m = it == imu_.begin() ? 0 : static_cast<std::size_t>(it - imu_.begin()) - 1;
  std::int64_t cur = ta;
  bool gap = false;
  for (; m < imu_.size() && cur < tb; ++m) {
    const ImuSample & s0 = imu_[m];
    const bool has_next = m + 1 < imu_.size();
    const std::int64_t seg_end = has_next ? std::min(imu_[m + 1].t, tb) : tb;
    if (seg_end <= cur) {continue;}
    gtsam::Vector3 acc = s0.acc, gyro = s0.gyro;
    if (has_next) {
      const ImuSample & s1 = imu_[m + 1];
      if (s1.t - s0.t > toNs(0.05)) {gap = true;}
      // linear interpolation at the middle of the sub-interval [cur, seg_end]
      const double mid = 0.5 * static_cast<double>(cur + seg_end);
      const double a = std::clamp((mid - static_cast<double>(s0.t)) / static_cast<double>(s1.t - s0.t), 0.0, 1.0);
      acc = s0.acc + a * (s1.acc - s0.acc);
      gyro = s0.gyro + a * (s1.gyro - s0.gyro);
    }
    pim.integrateMeasurement(acc, gyro, static_cast<double>(seg_end - cur) * 1e-9);
    cur = seg_end;
  }
  if (gap) {++stats_.imu_gaps;}
  return pim;
}

// ----------------------------------------------------------------------------------- factors

void LioBackend::processFactor(const stride_msgs::msg::LoFactor & f)
{
  const std::int64_t ti = stride_gtsam::stampNs(f.stamp_i), tj = stride_gtsam::stampNs(f.stamp_j);
  const auto pj = findNode(tj);
  const auto pi = findNode(ti);
  if (!pj || !pi || *pi >= *pj) {
    if (!nodes_.empty() && ti < nodes_.front().t) {
      ++(initialized_ ? stats_.lo_drop_outside_window : stats_.lo_drop_before_init);
    } else {
      ++stats_.lo_drop_unmatched;
    }
    return;
  }
  if (!initialized_ && !tryInit(*pi)) {
    ++stats_.lo_drop_before_init;
    return;
  }
  const Node & ni = nodes_[*pi];
  Node & nj = nodes_[*pj];
  if (!inGraph(ni) || !inGraph(nj)) {
    ++(ni.state == NodeState::PRE_INIT ? stats_.lo_drop_before_init : stats_.lo_drop_outside_window);
    return;
  }
  auto between = stride_gtsam::toBetweenFactor(f, X(ni.idx), X(nj.idx), imu_T_base_);
  if (!between) {
    ++stats_.lo_drop_not_spd;
    return;
  }
  if (p_.cov_scale != 1.0 || p_.robust != Robust::NONE) {
    const stride_gtsam::Relative r = stride_gtsam::toRelative(f, imu_T_base_);
    const gtsam::Matrix6 C = p_.cov_scale * r.covariance;
    staged_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(ni.idx), X(nj.idx),
      between->measured(), robustify(gtsam::noiseModel::Gaussian::Covariance(C)));
  } else {
    staged_graph_.add(*between);
  }
  if (f.health == stride_msgs::msg::LoFactor::HEALTH_DEGRADED) {++stats_.lo_degraded;}
  if (f.health == stride_msgs::msg::LoFactor::HEALTH_LOW_CONFIDENCE) {++stats_.lo_low_confidence;}
  nj.lo = true;
  const std::uint64_t idx_j = nj.idx;
  if (!update()) {
    ++stats_.lo_drop_solver;
    return;
  }
  ++stats_.lo_used;
  emitCausalUpTo(idx_j);
}

gtsam::SharedNoiseModel LioBackend::robustify(const gtsam::SharedNoiseModel & m) const
{
  switch (p_.robust) {
    case Robust::HUBER:
      return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(p_.robust_k), m);
    case Robust::CAUCHY:
      return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(p_.robust_k), m);
    case Robust::NONE: break;
  }
  return m;
}

bool LioBackend::tryInit(std::size_t pos_i)
{
  Node & ni = nodes_[pos_i];
  const std::int64_t t0 = ni.t - toNs(p_.init_window);
  gtsam::Vector3 acc = gtsam::Vector3::Zero(), gyro = gtsam::Vector3::Zero(), gyro2 = gtsam::Vector3::Zero();
  int n = 0;
  for (const auto & s : imu_) {
    if (s.t < t0) {continue;}
    if (s.t > ni.t) {break;}
    acc += s.acc;
    gyro += s.gyro;
    gyro2 += s.gyro.cwiseProduct(s.gyro);
    ++n;
  }
  if (n < 10) {return false;}
  acc /= n;
  gyro /= n;
  const gtsam::Vector3 gstd = (gyro2 / n - gyro.cwiseProduct(gyro)).cwiseMax(0.0).cwiseSqrt();
  if (acc.norm() < 0.5 * p_.gravity) {return false;}   // not a gravity reading
  // specific force at rest = R^T (0, 0, g): roll/pitch from it, yaw 0 (gauge)
  const double roll = std::atan2(acc.y(), acc.z());
  const double pitch = std::atan2(-acc.x(), std::hypot(acc.y(), acc.z()));
  State s;
  double yaw = 0.0;
  gtsam::Point3 pos = gtsam::Point3::Zero();
  gtsam::Vector3 bg = gtsam::Vector3::Zero();
  if (have_last_) {   // re-init after a failed restart: keep the heading/position/bias we had
    yaw = last_.pose.rotation().yaw();
    pos = last_.pose.translation();
    bg = last_.bias.gyroscope();
  } else if (p_.init_gyro_bias && gstd.maxCoeff() < p_.init_still_gyro) {
    bg = gyro;
  }
  s.pose = gtsam::Pose3(gtsam::Rot3::Ypr(yaw, pitch, roll), pos);
  s.vel = gtsam::Vector3::Zero();
  s.bias = gtsam::imuBias::ConstantBias(gtsam::Vector3::Zero(), bg);

  gtsam::ISAM2Params ip;
  ip.relinearizeThreshold = p_.relinearize_threshold;
  ip.relinearizeSkip = 1;
  ip.findUnusedFactorSlots = true;
  smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(p_.lag, ip);
  ++epoch_;
  cache_.clear();
  staged_graph_ = gtsam::NonlinearFactorGraph();
  staged_values_.clear();
  staged_ts_.clear();

  const double s_yaw = have_last_ ? std::max(p_.prior_sigma_yaw, p_.restart_sigma_rot) : p_.prior_sigma_yaw;
  const double s_pos = have_last_ ? std::max(p_.prior_sigma_pos, p_.restart_sigma_pos) : p_.prior_sigma_pos;
  staged_graph_.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(ni.idx), s.pose,
    worldPosePrior(s.pose.rotation(), p_.prior_sigma_tilt, s_yaw, s_pos));
  staged_graph_.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(V(ni.idx), s.vel,
    gtsam::noiseModel::Isotropic::Sigma(3, p_.prior_sigma_vel));
  staged_graph_.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(B(ni.idx), s.bias, biasPrior(p_));
  staged_values_.insert(X(ni.idx), s.pose);
  staged_values_.insert(V(ni.idx), s.vel);
  staged_values_.insert(B(ni.idx), s.bias);
  const double kt = keyTime(ni.t);
  staged_ts_[X(ni.idx)] = kt;
  staged_ts_[V(ni.idx)] = kt;
  staged_ts_[B(ni.idx)] = kt;
  cache_[ni.idx] = s;
  ni.state = NodeState::STAGED;
  ++stats_.nodes_in_graph;
  for (std::size_t q = 0; q < pos_i; ++q) {nodes_[q].causal_done = true;}   // before init: no output
  initialized_ = true;
  ++stats_.inits;
  for (std::size_t q = pos_i + 1; q < nodes_.size(); ++q) {
    stageNode(q);
    if (p_.use_legs) {pending_legs_.emplace_back(nodes_[q - 1].idx, nodes_[q].idx);}
  }
  return true;
}

void LioBackend::processLegs()
{
  auto interp = [this](std::int64_t t) -> std::optional<gtsam::Pose3> {
      auto it = std::lower_bound(legs_.begin(), legs_.end(), t,
          [](const std::pair<std::int64_t, gtsam::Pose3> & s, std::int64_t v) {return s.first < v;});
      if (it == legs_.end()) {return std::nullopt;}
      if (it->first == t) {return it->second;}
      if (it == legs_.begin()) {return std::nullopt;}
      const auto & s1 = *it;
      const auto & s0 = *(it - 1);
      if (static_cast<double>(s1.first - s0.first) * 1e-9 > p_.leg_max_gap) {return std::nullopt;}
      const double a = static_cast<double>(t - s0.first) / static_cast<double>(s1.first - s0.first);
      return s0.second.interpolateRt(s1.second, a);
    };
  while (!pending_legs_.empty()) {
    const auto [ia, ib] = pending_legs_.front();
    if (nodes_.empty() || ib < nodes_.front().idx || ib > nodes_.back().idx || ia < nodes_.front().idx) {
      pending_legs_.pop_front();
      ++stats_.leg_skipped;
      continue;
    }
    const Node & a = nodes_[static_cast<std::size_t>(ia - nodes_.front().idx)];
    const Node & b = nodes_[static_cast<std::size_t>(ib - nodes_.front().idx)];
    if (legs_.empty() || legs_.back().first < b.t) {break;}   // wait for the odometry to cover b
    pending_legs_.pop_front();
    const auto Ta = interp(a.t), Tb = interp(b.t);
    if (!Ta || !Tb || !inGraph(a) || !inGraph(b)) {
      ++stats_.leg_skipped;
      continue;
    }
    const gtsam::Pose3 rel = imu_T_base_ * Ta->between(*Tb) * imu_T_base_.inverse();
    const double sc = std::max(1e-3, static_cast<double>(b.t - a.t) * 1e-9 / 0.1);
    gtsam::Vector6 var;
    var << gtsam::Vector3::Constant(std::pow(p_.leg_sigma_rot * sc, 2)),
      gtsam::Vector3::Constant(std::pow(p_.leg_sigma_trans * sc, 2));
    const gtsam::Matrix6 Ad = imu_T_base_.AdjointMap();
    gtsam::Matrix6 C = Ad * var.asDiagonal() * Ad.transpose();
    C = 0.5 * (C + C.transpose());
    staged_graph_.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(a.idx), X(b.idx), rel,
      gtsam::noiseModel::Gaussian::Covariance(C));
    ++stats_.leg_used;
  }
}

// ------------------------------------------------------------------------------------ solver

bool LioBackend::update()
{
  if (!smoother_ || (staged_graph_.empty() && staged_values_.empty())) {return true;}
  const auto w0 = std::chrono::steady_clock::now();
  gtsam::Values est;
  try {
    smoother_->update(staged_graph_, staged_values_, staged_ts_);
    for (int i = 1; i < p_.iterations; ++i) {smoother_->update();}
    est = smoother_->calculateEstimate();
  } catch (const std::exception & e) {
    staged_graph_ = gtsam::NonlinearFactorGraph();
    staged_values_.clear();
    staged_ts_.clear();
    restart(firstLine(e.what()));
    return false;
  }
  staged_graph_ = gtsam::NonlinearFactorGraph();
  staged_values_.clear();
  staged_ts_.clear();
  update_ms_.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - w0).count());
  ++stats_.updates;

  // read the new estimate; nodes no longer in the smoother were marginalised: their last
  // estimate (from the previous update) is the smoothed one
  std::map<std::uint64_t, State> fresh;
  for (const auto & n : nodes_) {
    if (!inGraph(n) || !est.exists(X(n.idx))) {continue;}
    State s{est.at<gtsam::Pose3>(X(n.idx)), est.at<gtsam::Vector3>(V(n.idx)),
      est.at<gtsam::imuBias::ConstantBias>(B(n.idx))};
    if (!finite(s.pose) || !s.vel.allFinite() || !s.bias.vector().allFinite()) {
      restart("non-finite estimate");
      return false;
    }
    fresh.emplace(n.idx, s);
  }
  for (auto & n : nodes_) {
    if (!inGraph(n)) {continue;}
    auto it = fresh.find(n.idx);
    if (it == fresh.end()) {
      finalise(n);
      n.state = NodeState::DONE;
      cache_.erase(n.idx);
    } else {
      cache_[n.idx] = it->second;
      n.state = NodeState::ACTIVE;
      last_ = it->second;
      have_last_ = true;
    }
  }
  return true;
}

void LioBackend::restart(const std::string & reason)
{
  ++stats_.restarts;
  stats_.last_restart_reason = reason;
  Node * newest = nullptr;
  for (auto & n : nodes_) {
    if (inGraph(n)) {newest = &n;}
  }
  for (auto & n : nodes_) {
    if (!inGraph(n) || &n == newest) {continue;}
    finalise(n);
    n.state = NodeState::DONE;
  }
  pending_legs_.clear();
  if (newest == nullptr) {
    cache_.clear();
    initialized_ = false;
    return;
  }
  const State s = cache_.at(newest->idx);
  cache_.clear();
  cache_[newest->idx] = s;
  last_ = s;
  have_last_ = true;

  gtsam::ISAM2Params ip = smoother_->params();
  smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(p_.lag, ip);
  ++epoch_;
  gtsam::NonlinearFactorGraph g;
  gtsam::Values v;
  gtsam::FixedLagSmoother::KeyTimestampMap ts;
  gtsam::Vector6 sp;
  sp << gtsam::Vector3::Constant(p_.restart_sigma_rot), gtsam::Vector3::Constant(p_.restart_sigma_pos);
  const std::uint64_t k = newest->idx;
  g.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(k), s.pose, gtsam::noiseModel::Diagonal::Sigmas(sp));
  g.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(V(k), s.vel,
    gtsam::noiseModel::Isotropic::Sigma(3, p_.restart_sigma_vel));
  g.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(B(k), s.bias, biasPrior(p_));
  v.insert(X(k), s.pose);
  v.insert(V(k), s.vel);
  v.insert(B(k), s.bias);
  const double kt = keyTime(newest->t);
  ts[X(k)] = kt;
  ts[V(k)] = kt;
  ts[B(k)] = kt;
  try {
    smoother_->update(g, v, ts);
    newest->state = NodeState::ACTIVE;
  } catch (const std::exception &) {
    // a prior-only graph does not fail; if it does, wait for the next factor to re-initialise
    finalise(*newest);
    newest->state = NodeState::DONE;
    cache_.clear();
    smoother_.reset();
    initialized_ = false;
  }
}

// ------------------------------------------------------------------------------------ output

NodeEstimate LioBackend::estimateOf(const Node & n) const
{
  const State & s = cache_.at(n.idx);
  NodeEstimate e;
  e.t_ns = n.t;
  e.T_w_imu = s.pose;
  e.v_w = s.vel;
  e.bias = s.bias;
  e.lo = n.lo;
  e.epoch = epoch_;
  return e;
}

void LioBackend::emitCausalUpTo(std::uint64_t idx_max)
{
  for (auto & n : nodes_) {
    if (n.idx > idx_max) {break;}
    if (!inGraph(n) || n.causal_done) {continue;}
    causal_.push_back(estimateOf(n));
    n.causal_done = true;
    ++(n.lo ? stats_.causal_lo : stats_.causal_imu_only);
  }
}

void LioBackend::finalise(Node & n)
{
  if (!cache_.count(n.idx)) {return;}
  if (!n.causal_done) {
    causal_.push_back(estimateOf(n));
    ++(n.lo ? stats_.causal_lo : stats_.causal_imu_only);
    n.causal_done = true;
  }
  smoothed_.push_back(estimateOf(n));
  ++stats_.smoothed;
}

void LioBackend::finish()
{
  stats_.lo_drop_unmatched += pending_.size();
  pending_.clear();
  if (initialized_) {update();}
  for (auto & n : nodes_) {
    if (!inGraph(n)) {continue;}
    finalise(n);
    n.state = NodeState::DONE;
  }
  cache_.clear();
}

void LioBackend::pruneNodes()
{
  if (nodes_.empty()) {return;}
  const std::int64_t horizon = nodes_.back().t - toNs(p_.lag + 2.0);
  while (nodes_.size() > 1) {
    const Node & f = nodes_.front();
    if (inGraph(f) || f.t >= horizon) {break;}
    nodes_.pop_front();
  }
  while (!pending_legs_.empty() && pending_legs_.front().first < nodes_.front().idx) {
    pending_legs_.pop_front();
    ++stats_.leg_skipped;
  }
}

std::optional<std::size_t> LioBackend::findNode(std::int64_t t) const
{
  const std::int64_t tol = toNs(p_.node_match_tol);
  auto it = std::lower_bound(nodes_.begin(), nodes_.end(), t - tol,
      [](const Node & n, std::int64_t v) {return n.t < v;});
  if (it == nodes_.end() || it->t > t + tol) {return std::nullopt;}
  return static_cast<std::size_t>(it - nodes_.begin());
}

std::optional<NodeEstimate> LioBackend::latest() const
{
  for (auto it = nodes_.rbegin(); it != nodes_.rend(); ++it) {
    if (inGraph(*it) && cache_.count(it->idx)) {return estimateOf(*it);}
  }
  return std::nullopt;
}

std::vector<NodeEstimate> LioBackend::takeCausal() {return std::exchange(causal_, {});}
std::vector<NodeEstimate> LioBackend::takeSmoothed() {return std::exchange(smoothed_, {});}
std::vector<double> LioBackend::takeUpdateMs() {return std::exchange(update_ms_, {});}

}  // namespace stride_lio
