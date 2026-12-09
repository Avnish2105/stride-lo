// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
//
// stride_factor: use a STRIDE LoFactor in any estimator. Header-only, Eigen only: no ROS, no
// GTSAM, no Sophus. Copy this file into a project that has neither, or depend on the package.
//
// Conventions (the contract of stride_msgs/LoFactor, docs/INTEGRATION.md section 3):
//  * T_ij maps frame j into frame i ("pose of j seen from i"), in the base frame of the robot.
//  * Right (body-frame) perturbation:  T_ij,true = T_ij * Exp(xi),  xi ~ N(0, Sigma).
//  * Tangent order [rx ry rz tx ty tz] (rotation first), Exp/Log of SE(3) (not SO(3) x R^3).
//    GTSAM's Pose3 uses the same tangent, so Sigma is its noise model unchanged.
//    ROS messages (PoseWithCovariance, TwistWithCovariance) use [tx ty tz rx ry rz]: toRosOrder().
//
// What is here:
//  fromMsg       LoFactor (any type with its field names) -> Factor, rejecting unusable ones
//  inFrame       re-express T_ij and Sigma in your body frame (body_T_base, adjoint)
//  sqrtInformation, betweenError   for a least-squares backend (Ceres, g2o, your own)
//  toTwist       average body twist over [t_i, t_j] with covariance, for an EKF
//  log / exp / adjoint / ad        the SE(3) maps these are built on
// The chain bookkeeping a graph backend needs is in chain_tracker.hpp.
#pragma once

#include <cmath>
#include <cstdint>

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace stride_factor {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

/// LoFactor health values (stride_msgs/LoFactor HEALTH_*).
enum Health : std::uint8_t { OK = 0, DEGRADED = 1, LOW_CONFIDENCE = 2 };

/// One relative-pose measurement, as carried by stride_msgs/LoFactor.
struct Factor
{
  std::int64_t t_i_ns{0};                       ///< stamp_i [ns]
  std::int64_t t_j_ns{0};                       ///< stamp_j [ns]
  std::uint64_t chain_id{0};                    ///< never connect two chains
  Eigen::Quaterniond q_ij{Eigen::Quaterniond::Identity()};   ///< rotation of T_ij (unit)
  Vec3 t_ij{Vec3::Zero()};                      ///< translation of T_ij [m]
  Mat6 covariance{Mat6::Identity()};            ///< [rx ry rz tx ty tz], right perturbation
  std::uint8_t health{OK};
  std::uint32_t flags{0};

  double dt() const {return static_cast<double>(t_j_ns - t_i_ns) * 1e-9;}
  Eigen::Isometry3d pose() const
  {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = q_ij.toRotationMatrix();
    T.translation() = t_ij;
    return T;
  }
};

// --------------------------------------------------------------------------------- SE(3) maps

template<class T>
Eigen::Matrix<T, 3, 3> hat(const Eigen::Matrix<T, 3, 1> & v)
{
  Eigen::Matrix<T, 3, 3> m;
  m << T(0), -v(2), v(1),
    v(2), T(0), -v(0),
    -v(1), v(0), T(0);
  return m;
}

/// SE(3) logarithm [rot; trans] of (q, t). Templated so automatic differentiation (ceres::Jet,
/// Eigen::AutoDiffScalar) passes through; small-angle branches keep derivatives finite at 0.
template<class T>
Eigen::Matrix<T, 6, 1> log(const Eigen::Quaternion<T> & q_in, const Eigen::Matrix<T, 3, 1> & t)
{
  using std::atan2;
  using std::cos;
  using std::sin;
  using std::sqrt;
  Eigen::Quaternion<T> q = q_in;
  if (q.w() < T(0)) {q.coeffs() = -q.coeffs();}   // shortest rotation, theta in [0, pi]
  const Eigen::Matrix<T, 3, 1> v = q.vec();
  const T w = q.w();
  const T n2 = v.squaredNorm();
  Eigen::Matrix<T, 3, 1> phi;
  if (n2 < T(1e-10)) {
    phi = (T(2) / w) * (T(1) - n2 / (T(3) * w * w)) * v;
  } else {
    const T n = sqrt(n2);
    phi = (T(2) * atan2(n, w) / n) * v;
  }
  // V^-1 = I - W/2 + c W^2,  c = (1 - (theta/2) cot(theta/2)) / theta^2
  const T th2 = phi.squaredNorm();
  T c;
  if (th2 < T(1e-8)) {
    c = T(1) / T(12) + th2 / T(720);
  } else {
    const T half = sqrt(th2) / T(2);
    c = (T(1) - half * cos(half) / sin(half)) / th2;
  }
  const Eigen::Matrix<T, 3, 3> W = hat(phi);
  const Eigen::Matrix<T, 3, 3> Vinv = Eigen::Matrix<T, 3, 3>::Identity() - T(0.5) * W + c * W * W;
  Eigen::Matrix<T, 6, 1> xi;
  xi.template head<3>() = phi;
  xi.template tail<3>() = Vinv * t;
  return xi;
}

inline Vec6 log(const Eigen::Isometry3d & T)
{
  return log(Eigen::Quaterniond(T.linear()), Vec3(T.translation()));
}

/// SE(3) exponential of [rot; trans].
inline Eigen::Isometry3d exp(const Vec6 & xi)
{
  const Vec3 phi = xi.head<3>();
  const double th2 = phi.squaredNorm();
  const Mat3 W = hat(phi);
  double a, b;   // V = I + a W + b W^2
  Mat3 R;
  if (th2 < 1e-10) {
    a = 0.5 - th2 / 24.0;
    b = 1.0 / 6.0 - th2 / 120.0;
    R = Mat3::Identity() + W + 0.5 * W * W;
  } else {
    const double th = std::sqrt(th2);
    a = (1.0 - std::cos(th)) / th2;
    b = (th - std::sin(th)) / (th2 * th);
    R = Eigen::AngleAxisd(th, phi / th).toRotationMatrix();
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = R;
  T.translation() = (Mat3::Identity() + a * W + b * W * W) * xi.tail<3>();
  return T;
}

/// Adjoint of T in [rot; trans] order: T * Exp(xi) * T^-1 = Exp(adjoint(T) * xi).
inline Mat6 adjoint(const Eigen::Isometry3d & T)
{
  const Mat3 R = T.linear();
  Mat6 A = Mat6::Zero();
  A.topLeftCorner<3, 3>() = R;
  A.bottomRightCorner<3, 3>() = R;
  A.bottomLeftCorner<3, 3>() = hat(Vec3(T.translation())) * R;
  return A;
}

/// Small adjoint (Lie bracket matrix) of xi = [rot; trans].
inline Mat6 ad(const Vec6 & xi)
{
  Mat6 A = Mat6::Zero();
  A.topLeftCorner<3, 3>() = hat(Vec3(xi.head<3>()));
  A.bottomRightCorner<3, 3>() = A.topLeftCorner<3, 3>();
  A.bottomLeftCorner<3, 3>() = hat(Vec3(xi.tail<3>()));
  return A;
}

/// Inverse right Jacobian of SE(3): Log(Exp(xi) Exp(d)) = xi + Jr^-1(xi) d + O(d^2).
/// Series to second order; relative error below 1e-4 for |xi| < 0.5 (a factor spans 0.1-1 s).
inline Mat6 rightJacobianInverse(const Vec6 & xi)
{
  const Mat6 A = ad(xi);
  return Mat6::Identity() + 0.5 * A + (1.0 / 12.0) * A * A;
}

// ------------------------------------------------------------------------------ covariances

/// [r t] <-> [t r] (ROS PoseWithCovariance / TwistWithCovariance order). Its own inverse.
inline Mat6 toRosOrder(const Mat6 & C)
{
  Mat6 out;
  out.topLeftCorner<3, 3>() = C.bottomRightCorner<3, 3>();
  out.bottomRightCorner<3, 3>() = C.topLeftCorner<3, 3>();
  out.topRightCorner<3, 3>() = C.bottomLeftCorner<3, 3>();
  out.bottomLeftCorner<3, 3>() = C.topRightCorner<3, 3>();
  return out;
}

inline Vec6 toRosOrder(const Vec6 & v)
{
  Vec6 out;
  out << v.tail<3>(), v.head<3>();
  return out;
}

/// Finite, symmetric (relative 1e-9) and positive definite. Never use a factor that fails this.
inline bool isSpd(const Mat6 & C)
{
  if (!C.allFinite()) {return false;}
  const double scale = C.cwiseAbs().maxCoeff();
  if (!(scale > 0.0) || (C - C.transpose()).cwiseAbs().maxCoeff() > 1e-9 * scale) {return false;}
  const Eigen::LLT<Mat6> llt(C);
  return llt.info() == Eigen::Success;
}

/// S with S^T S = Sigma^-1 (S = L^-1, Sigma = L L^T): the whitened residual is S * e, and
/// |S e|^2 is the Mahalanobis distance. False if Sigma is not positive definite.
inline bool sqrtInformation(const Mat6 & C, Mat6 & S)
{
  if (!isSpd(C)) {return false;}
  const Eigen::LLT<Mat6> llt(C);
  S = llt.matrixL().solve(Mat6::Identity());
  return true;
}

// ----------------------------------------------------------------------------------- message

template<class Stamp>
std::int64_t stampNs(const Stamp & s)
{
  return static_cast<std::int64_t>(s.sec) * 1000000000LL + static_cast<std::int64_t>(s.nanosec);
}

/// Read a stride_msgs/LoFactor (or any type with its field names). Returns false, and the
/// factor must be dropped, if the quaternion is not unit (|1 - |q|| > 1e-3), anything is not
/// finite, stamp_j is not after stamp_i, or Sigma is not symmetric positive definite.
template<class Msg>
bool fromMsg(const Msg & m, Factor & f)
{
  f.t_i_ns = stampNs(m.stamp_i);
  f.t_j_ns = stampNs(m.stamp_j);
  f.chain_id = m.chain_id;
  const auto & o = m.t_ij.orientation;
  const auto & p = m.t_ij.position;
  const Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
  const double qn = q.norm();
  f.t_ij = Vec3(p.x, p.y, p.z);
  for (Eigen::Index r = 0; r < 6; ++r) {
    for (Eigen::Index c = 0; c < 6; ++c) {
      f.covariance(r, c) = m.covariance[static_cast<std::size_t>(6 * r + c)];
    }
  }
  f.health = m.health;
  f.flags = m.flags;
  if (!std::isfinite(qn) || std::abs(qn - 1.0) > 1e-3 || !f.t_ij.allFinite()) {return false;}
  f.q_ij = Eigen::Quaterniond(q.coeffs() / qn);
  return f.t_j_ns > f.t_i_ns && isSpd(f.covariance);
}

/// The same measurement in another frame rigidly attached to the base (your estimator's body or
/// IMU frame): T' = B T B^-1, Sigma' = Ad(B) Sigma Ad(B)^T, B = body_T_base (pose of the base
/// frame in the body frame).
inline Factor inFrame(const Factor & f, const Eigen::Isometry3d & body_T_base)
{
  Factor g = f;
  const Eigen::Isometry3d T = body_T_base * f.pose() * body_T_base.inverse();
  g.q_ij = Eigen::Quaterniond(T.linear()).normalized();
  g.t_ij = T.translation();
  const Mat6 A = adjoint(body_T_base);
  g.covariance = A * f.covariance * A.transpose();
  g.covariance = 0.5 * (g.covariance + g.covariance.transpose());
  return g;
}

// ------------------------------------------------------------------------- least squares

/// Residual of a between factor at poses T_i = (q_i, t_i), T_j = (q_j, t_j) (world_T_body):
/// e = Log(T_ij^-1 * T_i^-1 * T_j), the same as gtsam::BetweenFactor<Pose3>. Whitened:
/// sqrtInformation(Sigma) * e. Templated for automatic differentiation, e.g. in a Ceres cost:
///   template <class T> bool operator()(const T* qi, const T* ti, const T* qj, const T* tj, T* r) const
///   { Eigen::Map<Eigen::Matrix<T,6,1>> res(r);
///     res = S_.cast<T>() * betweenError(Eigen::Map<const Eigen::Quaternion<T>>(qi), ..., f_);
///     return true; }
template<class T>
Eigen::Matrix<T, 6, 1> betweenError(
  const Eigen::Quaternion<T> & q_i, const Eigen::Matrix<T, 3, 1> & t_i,
  const Eigen::Quaternion<T> & q_j, const Eigen::Matrix<T, 3, 1> & t_j, const Factor & f)
{
  const Eigen::Quaternion<T> qi_inv = q_i.conjugate();
  const Eigen::Quaternion<T> q_rel = qi_inv * q_j;
  const Eigen::Matrix<T, 3, 1> t_rel = qi_inv * (t_j - t_i);
  const Eigen::Quaternion<T> qm_inv = f.q_ij.conjugate().template cast<T>();
  const Eigen::Quaternion<T> q_e = qm_inv * q_rel;
  const Eigen::Matrix<T, 3, 1> t_e = qm_inv * (t_rel - f.t_ij.template cast<T>());
  return log(q_e, t_e);
}

// --------------------------------------------------------------------------------- EKF

/// Average body twist over [t_i, t_j] of the factor's frame, [wx wy wz vx vy vz] (rad/s, m/s),
/// with covariance in that order. Exact for a constant body twist: T_ij = Exp(dt * xi).
/// Sigma_twist = Jr^-1 Sigma Jr^-T / dt^2. Degenerate directions (sigma 1 m / 0.5 rad over the
/// factor) become a large twist variance there, which an EKF then ignores, as it should.
/// For ROS (TwistWithCovarianceStamped, robot_localization) apply toRosOrder() to both.
struct Twist
{
  Vec6 xi{Vec6::Zero()};
  Mat6 covariance{Mat6::Identity()};
};

inline bool toTwist(const Factor & f, Twist & out)
{
  const double dt = f.dt();
  if (!(dt > 0.0)) {return false;}
  const Vec6 l = log(f.q_ij, f.t_ij);
  const Mat6 J = rightJacobianInverse(l);
  out.xi = l / dt;
  out.covariance = J * f.covariance * J.transpose() / (dt * dt);
  out.covariance = 0.5 * (out.covariance + out.covariance.transpose());
  return true;
}

}  // namespace stride_factor
