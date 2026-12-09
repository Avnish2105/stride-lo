// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// URDF (robot_description) -> stride::KinematicModel for the S1 leg self-filter.
#pragma once

#include <string>

#include "stride_core/preprocess/kinematics.hpp"

namespace stride_ros {

/// Parse a URDF XML string; root = the base frame (link name).
bool kinematicsFromUrdf(const std::string & xml, const std::string & root, double link_radius,
  double foot_radius, stride::KinematicModel & out, std::string & error);

}  // namespace stride_ros
