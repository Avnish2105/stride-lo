// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// Gyro bias and gravity direction owned by the stack (docs/DESIGN.md contract 2, S9, state
// machine): estimated over standstill windows (DECISIONS I2), never taken from the graph.
#pragma once

#include "stride_core/config/config.hpp"
#include "stride_core/deskew/imu_buffer.hpp"

namespace stride {

class BiasEstimator
{
public:
  explicit BiasEstimator(const Config & cfg) : cfg_(cfg.standstill) {}

  /// Standstill evidence for the scan interval (t0, t1] with the LO pose at t1. `still`: the
  /// per-scan gates passed (joints, gyro, gross LO motion). Returns true when a window of
  /// standstill.min_duration completed with mean LO motion per scan below lo_motion_max /
  /// lo_rot_max (DECISIONS I2); then, if `imu` has samples in it, bias and gravity are updated.
  bool update(bool still, TimeNs t0, TimeNs t1, const ImuBuffer * imu, const SE3 & T_lo);

  void closeWindow() {open_ = false;}
  bool calibrated() const {return calibrated_;}
  bool hasGravity() const {return has_gravity_;}
  const Vec3 & bias() const {return bias_;}
  /// Mean specific force direction in the IMU frame (points "up" at rest).
  const Vec3 & gravityUp() const {return gravity_up_;}
  double windowDuration(TimeNs now) const {return open_ ? toSec(now - start_) : 0.0;}
  std::uint64_t updates() const {return updates_;}
  /// For a warm restart of a new process (not used by default).
  void setBias(const Vec3 & b) {bias_ = b; calibrated_ = true;}
  /// Bias and gravity estimated from motion at a cold INIT (MotionBias, DECISIONS I76). The
  /// first standstill window after it replaces the bias (I79); later ones blend (bias_alpha).
  void setFromMotion(const Vec3 & b, const Vec3 * gravity_up)
  {
    bias_ = b;
    calibrated_ = true;
    from_motion_ = true;
    if (gravity_up) {
      gravity_up_ = *gravity_up;
      has_gravity_ = true;
    }
    ++updates_;
  }

private:
  Config::Standstill cfg_;
  bool open_{false};
  TimeNs start_{0};
  TimeNs last_{0};
  SE3 T_start_;
  int scans_{0};
  Vec6 sum_half_[2]{Vec6::Zero(), Vec6::Zero()};   ///< LO pose (tangent at T_start_) per half
  int n_half_[2]{0, 0};
  Vec3 sum_gyro_{Vec3::Zero()};
  Vec3 sum_acc_{Vec3::Zero()};
  int count_{0};
  bool calibrated_{false};
  bool from_motion_{false};   ///< the bias is a motion estimate, not yet replaced at a standstill
  bool has_gravity_{false};
  Vec3 bias_{Vec3::Zero()};
  Vec3 gravity_up_{Vec3::UnitZ()};
  std::uint64_t updates_{0};
};

/// Gyro bias and gravity direction while moving (cold INIT without standstill, DECISIONS I76).
/// Per INIT step the LO rotation (LiDAR registration, IMU frame) is compared with the raw gyro
/// rotation: log(dR_lo^-1 dR_gyro) ~ bias * dt, summed over the window (registration errors
/// telescope along consecutive steps). Information flows LO -> IMU only (hard rule 1).
/// Gravity: the accelerometer mean of each step, rotated into the window frame by the composed
/// LO steps; a trotting body's mean acceleration over the window is small against g.
class MotionBias
{
public:
  explicit MotionBias(const Config & cfg) : cfg_(cfg.init) {}

  void reset();
  /// One step (t0, t1]: dR_lo = LO rotation over it in the IMU frame. Returns true when a window
  /// of init.moving_window completed and the bias of its two halves agrees within
  /// init.moving_bias_tol; then bias() / gravityUp() hold the result (gravity in the IMU frame
  /// at t1). An inconsistent window starts again.
  bool addStep(TimeNs t0, TimeNs t1, const SO3 & dR_lo, const ImuBuffer & imu);
  /// A step without an LO rotation (the INIT map restarted): orientation continues on the gyro.
  void skipStep(TimeNs t0, TimeNs t1, const ImuBuffer & imu);

  const Vec3 & bias() const {return bias_;}
  bool hasGravity() const {return has_gravity_;}
  const Vec3 & gravityUp() const {return gravity_up_;}

private:
  Config::Init cfg_;
  double dt_[2]{0.0, 0.0};                         ///< per half: summed step time [s]
  Vec3 res_[2]{Vec3::Zero(), Vec3::Zero()};        ///< per half: summed log(dR_lo^-1 dR_gyro)
  double total_{0.0};                              ///< window time incl. skipped steps [s]
  SO3 R_w_;                                        ///< IMU orientation in the window frame
  Vec3 acc_sum_{Vec3::Zero()};                     ///< rotated accelerometer x dt
  double acc_dt_{0.0};
  Vec3 bias_{Vec3::Zero()};
  Vec3 gravity_up_{Vec3::UnitZ()};
  bool has_gravity_{false};
};

}  // namespace stride
