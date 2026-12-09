// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_sim: descriptions of the synthetic rig shared by the sensor node, the world generator and
// the Gazebo plugin (all driven by the same stride_synth scenario, so geometry, motion and sensor
// data agree exactly).
#pragma once

#include <string>

#include "stride_synth/simulator.hpp"

namespace stride_sim {

/// URDF of the synthetic quadruped (base, 4 legs x HAA/HFE/KFE, livox_frame) for
/// /robot_description: the STRIDE node's leg self-filter is built from it.
std::string rigUrdf(const stride::synth::Scenario & sc, const stride::synth::SyntheticRobot & robot);

/// rigUrdf with visual geometry (body box, leg segments, feet, Mid-360 puck), for RViz only.
/// Kept separate so the self-filter's /robot_description input never changes.
std::string rigVizUrdf(const stride::synth::Scenario & sc, const stride::synth::SyntheticRobot & robot);

/// Gazebo world (SDF 1.9) with the scenario's static primitives, one model per walker
/// (walker_<i>), the rig model `stride_rig` and the stride_sim KinematicRig system plugin that moves
/// them along the scenario trajectories.
std::string worldSdf(const std::string & scenario, std::uint64_t seed, const stride::synth::Scenario & sc);

}  // namespace stride_sim
