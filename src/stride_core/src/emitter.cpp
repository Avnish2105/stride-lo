// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
#include "stride_core/emit/emitter.hpp"

#include <algorithm>

namespace stride {

SE3 FrameRecord::motionTo(TimeNs t) const
{
  if (t == t_ref) {return SE3();}
  const double dt = toSec(t - t_ref);
  SO3 Rt;
  if (step > 0.0) {
    const double u = std::clamp((dt - rel_start) / step, 0.0, static_cast<double>(kRotSamples - 1));
    const int k = std::min(static_cast<int>(u), kRotSamples - 2);
    const double a = u - k;
    const SO3 & R0 = R[static_cast<std::size_t>(k)];
    const SO3 & R1 = R[static_cast<std::size_t>(k) + 1];
    Rt = R0 * SO3::exp(a * (R0.inverse() * R1).log());
  }
  return SE3(Rt, Rt * lever - lever + v_lidar * dt);
}

Emitter::Emitter(const Config & cfg, std::size_t max_points, const SE3 & T_base_lidar)
: request_mode_(cfg.emit.mode == "request"),
  gap_trans_per_s_(cfg.cov.gap_trans_per_s),
  gap_rot_per_s_(cfg.cov.gap_rot_deg_per_s * kDegToRad),
  long_cov_scale_(cfg.long_map.enable ? cfg.long_map.cov_scale : 0.0),
  lever_(T_base_lidar.translation().norm()),
  overlap_threshold_(cfg.emit.overlap_new_kf),
  coarse_ratio_(cfg.voxel.coarse_ratio),
  tolerance_(fromSec(cfg.emit.request_tolerance)),
  max_age_(fromSec(cfg.emit.request_max_age)),
  T_base_lidar_(T_base_lidar),
  T_lidar_base_(T_base_lidar.inverse()),
  Ad_base_lidar_(adjointRT(T_base_lidar)),
  requests_(static_cast<std::size_t>(cfg.limits.request_buffer)),
  records_(static_cast<std::size_t>(cfg.limits.frame_records)),
  last_voxels_(max_points)
{
}

void Emitter::addRequest(TimeNs t)
{
  ++received_;
  // keep sorted, ignore duplicates; when full drop the oldest
  std::size_t pos = static_cast<std::size_t>(
    std::lower_bound(requests_.begin(), requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_), t) -
    requests_.begin());
  if (pos < num_requests_ && requests_[pos] == t) {
    --received_;   // duplicate of a pending request
    return;
  }
  if (num_requests_ == requests_.size()) {
    std::copy(requests_.begin() + 1, requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_), requests_.begin());
    --num_requests_;
    ++dropped_;
    if (pos > 0) {--pos;}
  }
  std::copy_backward(requests_.begin() + static_cast<std::ptrdiff_t>(pos),
    requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_),
    requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_ + 1));
  requests_[pos] = t;
  ++num_requests_;
  // expire requests far behind the newest one (the backend has moved on)
  const TimeNs newest = requests_[num_requests_ - 1];
  std::size_t first = 0;
  while (first < num_requests_ && requests_[first] < newest - max_age_) {
    ++first;
    ++missed_;
  }
  if (first > 0) {
    std::copy(requests_.begin() + static_cast<std::ptrdiff_t>(first),
      requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_), requests_.begin());
    num_requests_ -= first;
  }
}

bool Emitter::firstRequestIn(TimeNs t_start, TimeNs t_end, TimeNs & t_req) const
{
  for (std::size_t i = 0; i < num_requests_; ++i) {
    const TimeNs t = requests_[i];
    if (t < t_start - tolerance_) {continue;}
    if (t > t_end + tolerance_) {break;}
    if (last_.valid && t <= last_.t) {continue;}
    t_req = t;
    return true;
  }
  return false;
}

FrameRecord * Emitter::findRecord(TimeNs t)
{
  FrameRecord * best = nullptr;
  TimeNs best_dist = 0;
  for (auto & r : records_) {
    if (!r.valid || !r.contains(t, tolerance_)) {continue;}
    const TimeNs dist = t < r.t_start ? r.t_start - t : (t > r.t_end ? t - r.t_end : 0);
    if (!best || dist < best_dist) {
      best = &r;
      best_dist = dist;
    }
  }
  return best;
}

int Emitter::answerRequests(FactorList & out)
{
  if (!request_mode_) {return 0;}
  const int before = out.size;
  std::size_t first = 0;
  while (first < num_requests_) {
    const TimeNs t = requests_[first];
    if (t > processed_until_ + tolerance_) {break;}   // its scan has not been processed yet
    if (out.full()) {break;}                         // keep for the next call
    ++first;
    if (last_.valid && t <= last_.t) {++missed_; continue;}   // behind the chain head
    FrameRecord * r = findRecord(t);
    if (!r || r->answered) {++missed_; continue;}   // rejected scan, or a 2nd request (I12)
    emitFrame(*r, t, true, out);
    r->answered = true;
    ++answered_;
  }
  std::copy(requests_.begin() + static_cast<std::ptrdiff_t>(first),
    requests_.begin() + static_cast<std::ptrdiff_t>(num_requests_), requests_.begin());
  num_requests_ -= first;
  return out.size - before;
}

void Emitter::startChain(std::uint64_t chain_id)
{
  chain_id_ = chain_id;
  last_ = Frame{};
  for (auto & r : records_) {r.valid = false;}
  last_voxels_.clear();
}

FrameRecord & Emitter::newRecord()
{
  FrameRecord & r = records_[next_record_];
  next_record_ = (next_record_ + 1) % records_.size();
  r.valid = true;
  r.answered = false;
  r.attrs = FactorOut{};
  r.rejects_before = rejects_;
  r.recoveries = recoveries_;
  return r;
}

void Emitter::rememberFrame(const Cloud & cloud, const SE3 & T_odom_lidar, double voxel)
{
  last_voxels_.clear();
  last_voxel_size_ = coarse_ratio_ * voxel;
  const double inv = 1.0 / last_voxel_size_;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const Vec3 p = T_odom_lidar * cloud.points[i].head<3>();
    const Eigen::Vector3i c = voxelOf(p, inv);
    last_voxels_.insert(packVoxel(c.x(), c.y(), c.z()));
  }
}

double Emitter::overlap(const Cloud & cloud, const SE3 & T_odom_lidar) const
{
  if (!last_.valid || cloud.size() == 0) {return 0.0;}
  const double inv = 1.0 / last_voxel_size_;
  std::size_t hit = 0;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const Vec3 p = T_odom_lidar * cloud.points[i].head<3>();
    const Eigen::Vector3i c = voxelOf(p, inv);
    if (last_voxels_.contains(packVoxel(c.x(), c.y(), c.z()))) {++hit;}
  }
  return static_cast<double>(hit) / static_cast<double>(cloud.size());
}

void Emitter::setSigmaTerms(bool on)
{
  if (on && !terms_log_) {
    terms_log_ = std::make_unique<SigmaTermsLog>();
    last_terms_ = std::make_unique<SigmaTerms>();
    terms_j_ = std::make_unique<SigmaTerms>();
    terms_f_ = std::make_unique<SigmaTerms>();
  }
  terms_on_ = on;
}

const SigmaTermsLog & Emitter::sigmaTermsLog() const
{
  static const SigmaTermsLog kEmpty{};
  return terms_log_ ? *terms_log_ : kEmpty;
}

bool Emitter::emitNewest(const FrameRecord & rec, const Cloud & cloud, double voxel, FactorList & out)
{
  if (out.full()) {return false;}
  const bool produced = emitFrame(rec, rec.t_ref, false, out);
  rememberFrame(cloud, rec.T_odom_lidar, voxel);
  return produced;
}

bool Emitter::emitFrame(const FrameRecord & rec, TimeNs t, bool requested, FactorList & out)
{
  // frame j at t: registered pose moved along the scan's own deskew model (I23)
  const SE3 D = rec.motionTo(t);
  const SE3 T_odom_base = rec.T_odom_lidar * D * T_lidar_base_;
  const Mat6 Ad_shift = adjointRT(D.inverse());
  const Mat6 cov_lidar = Ad_shift * rec.cov_lidar * Ad_shift.transpose();
  const Mat6 cov_base = Ad_base_lidar_ * cov_lidar * Ad_base_lidar_.transpose();

  FactorOut f = rec.attrs;
  const Mat6 Ad_dir = Ad_base_lidar_ * Ad_shift;
  if (terms_on_) {
    terms_j_->clear();
    terms_j_->addTransformed(rec.terms, Ad_dir);
    terms_f_->clear();
  }
  for (int k = 0; k < f.num_degenerate; ++k) {
    const Vec6 db = Ad_dir * rec.attrs.degenerate_directions[static_cast<std::size_t>(k)];
    const double n = db.norm();
    f.degenerate_directions[static_cast<std::size_t>(k)] = n > 0.0 ? Vec6(db / n) : db;
  }
  if (requested) {f.flags |= flags::REQUESTED;}
  f.chain_id = chain_id_;
  f.t_j = t;

  bool produced = false;
  if (last_.valid) {
    f.t_i = last_.t;
    f.T_ij = last_.T_odom_base.inverse() * T_odom_base;
    const bool gap = rec.rejects_before > last_.rejects_before;
    if (gap || last_.health != health::OK) {
      f.covariance = transportCovariance(f.T_ij.inverse(), last_.cov) + cov_base;
      if (gap) {f.flags |= flags::SPANS_GAP;}
      if (terms_on_) {terms_f_->addTransformed(*last_terms_, adjointRT(f.T_ij.inverse()));}
    } else {
      f.covariance = cov_base;
    }
    if (terms_on_) {terms_f_->addTransformed(*terms_j_, Mat6::Identity());}
    if (rec.recoveries > last_.recoveries) {f.flags |= flags::AFTER_RECOVERY;}
    // Across rejected scans / a recovery the frames were registered with seeds that crossed the
    // gap: grow Σ with the factor interval (DECISIONS I46; GrandTour: 9.6 % false accepts, up to
    // 1.4 m, under Σ_i + Σ_j alone). Default 0: unchanged.
    if (terms_on_ && (f.flags & (flags::SPANS_GAP | flags::AFTER_RECOVERY))) {
      const double span = toSec(t - last_.t);
      terms_f_->addRot(sigma_term::GAP_R, span * span);
      terms_f_->addTrans(sigma_term::GAP_T, span * span);
    }
    if ((f.flags & (flags::SPANS_GAP | flags::AFTER_RECOVERY)) &&
      (gap_trans_per_s_ > 0.0 || gap_rot_per_s_ > 0.0))
    {
      const double span = toSec(t - last_.t);
      const double sr = gap_rot_per_s_ * span, st = gap_trans_per_s_ * span;
      f.covariance.topLeftCorner<3, 3>() += sr * sr * Mat3::Identity();
      f.covariance.bottomRightCorner<3, 3>() += st * st * Mat3::Identity();
    }
    // Long map (I53): every correction applied inside the factor span is a jump of the
    // relative motion; cover it (isotropic, >= scale * delta delta^T). Off: never runs.
    if (long_cov_scale_ > 0.0) {
      const double dr = rec.corr_rot - last_.corr_rot;
      const double dt = rec.corr_trans - last_.corr_trans + dr * lever_;
      if (dr > 0.0 || dt > 0.0) {
        f.covariance.topLeftCorner<3, 3>() += long_cov_scale_ * dr * dr * Mat3::Identity();
        f.covariance.bottomRightCorner<3, 3>() += long_cov_scale_ * dt * dt * Mat3::Identity();
        if (terms_on_) {
          Mat6 m = Mat6::Zero();
          m.topLeftCorner<3, 3>() = long_cov_scale_ * dr * dr * Mat3::Identity();
          m.bottomRightCorner<3, 3>() = long_cov_scale_ * dt * dt * Mat3::Identity();
          terms_f_->add(sigma_term::FIXED, 0, m);
        }
      }
    }
    f.covariance = 0.5 * (f.covariance + f.covariance.transpose());
  }
  if (f.flags & flags::WHOLE_FACTOR_MASK) {f.health = health::LOW_CONFIDENCE;}
  // LiDAR-only (I65): along a degenerate direction the value is the seed, and across a gap or a
  // recovery that seed is a constant-velocity guess with no gyro behind it (open field: 72 deg
  // yaw error). Emit nothing; the chain continues from this frame.
  const bool guessed = (f.flags & flags::LIDAR_ONLY) && f.num_degenerate > 0 &&
    (f.flags & (flags::SPANS_GAP | flags::AFTER_RECOVERY));
  if (last_.valid && !guessed) {
    out.push(f);
    produced = true;
    ++factors_;
    if (terms_on_) {
      if (SigmaTermsRecord * r = terms_log_->next()) {
        r->t_i = f.t_i;
        r->t_j = f.t_j;
        r->T_ij = f.T_ij;
        r->flags = f.flags;
        r->health = f.health;
        r->covariance = f.covariance;
        r->terms = *terms_f_;
      }
    }
  } else if (!last_.valid) {
    ++anchors_;
  }
  last_.valid = true;
  last_.t = t;
  last_.T_odom_base = T_odom_base;
  last_.cov = cov_base;
  if (terms_on_) {*last_terms_ = *terms_j_;}
  last_.health = f.health;
  last_.corr_rot = rec.corr_rot;
  last_.corr_trans = rec.corr_trans;
  last_.rejects_before = rec.rejects_before;
  last_.recoveries = rec.recoveries;
  return produced;
}

}  // namespace stride
