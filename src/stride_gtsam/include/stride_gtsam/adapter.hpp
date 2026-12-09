// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_gtsam: stride_msgs/LoFactor -> gtsam::BetweenFactor<Pose3> (docs/DESIGN.md "Interfaces").
//
// Conventions (CONTRIBUTING.md rule 3): LoFactor carries T_ij (base_i -> base_j) and a 6x6 Sigma in
// [rx ry rz tx ty tz] order with RIGHT perturbation, T_ij,true = T_ij * Exp(xi), xi ~ N(0, Sigma).
// GTSAM's Pose3 (built with POSE3_EXPMAP) uses the same tangent (rotation first, local/right
// perturbation), so Sigma maps 1:1 onto noiseModel::Gaussian::Covariance in the base frame.
// A backend whose state frame is not `base` (factor_graph_estimator: the IMU frame) passes
// body_T_base:  T_body,ij = body_T_base * T_ij * body_T_base^-1,
//               Sigma_body = Ad(body_T_base) Sigma Ad(body_T_base)^T.
#pragma once

#include <cstdint>
#include <optional>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/slam/BetweenFactor.h>
#include <stride_factor/chain_tracker.hpp>
#include <stride_msgs/msg/lo_factor.hpp>

namespace stride_gtsam {

using LoFactor = stride_msgs::msg::LoFactor;

/// Nanoseconds of a builtin_interfaces/Time.
inline std::int64_t stampNs(const builtin_interfaces::msg::Time & t)
{
  return static_cast<std::int64_t>(t.sec) * 1000000000LL + static_cast<std::int64_t>(t.nanosec);
}

struct Relative
{
  gtsam::Pose3 T_ij;             ///< body_i -> body_j
  gtsam::Matrix6 covariance;     ///< [rx ry rz tx ty tz], right perturbation, body frame
};

/// T_ij and Sigma of the message, expressed in the backend body frame.
Relative toRelative(const LoFactor & msg, const gtsam::Pose3 & body_T_base = gtsam::Pose3());

/// BetweenFactor<Pose3>(key_i, key_j) with the full covariance; nullopt if Sigma is not
/// symmetric positive definite (never add such a factor).
std::optional<gtsam::BetweenFactor<gtsam::Pose3>> toBetweenFactor(
  const LoFactor & msg, gtsam::Key key_i, gtsam::Key key_j,
  const gtsam::Pose3 & body_T_base = gtsam::Pose3());

/// Which factors may be added (chain breaks, duplicates): the backend-agnostic tracker from
/// stride_factor (chain_tracker.hpp), shared with non-GTSAM consumers.
using ChainTracker = stride_factor::ChainTracker;
using stride_factor::toString;

}  // namespace stride_gtsam
