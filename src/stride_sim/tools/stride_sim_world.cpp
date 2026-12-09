// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 The stride-lo authors
// stride_sim_world <scenario> [--seed N] [--start-delay S] [--loop] > world.sdf
// stride_sim_world <scenario> [--seed N] --urdf > rig_viz.urdf
// Gazebo world of an stride_synth scenario (static primitives, walkers, the rig) with the
// KinematicRig plugin, so Gazebo shows exactly what stride_sim_rig's sensors see. --urdf prints the
// rig's URDF with visuals instead (RViz robot model; not the self-filter's input).
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "stride_sim/rig_description.hpp"

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: stride_sim_world <scenario> [--seed N] [--start-delay S] [--loop] [--urdf]\n");
    return 2;
  }
  const std::string name = argv[1];
  std::uint64_t seed = 1;
  double delay = 3.0;
  bool loop = false;
  bool urdf = false;
  for (int i = 2; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) {seed = std::strtoull(argv[++i], nullptr, 10);}
    else if (!std::strcmp(argv[i], "--start-delay") && i + 1 < argc) {delay = std::atof(argv[++i]);}
    else if (!std::strcmp(argv[i], "--loop")) {loop = true;}
    else if (!std::strcmp(argv[i], "--urdf")) {urdf = true;}
  }
  if (urdf) {
    const stride::synth::Simulator sim(stride::synth::makeScenario(name, seed));
    std::fputs(stride_sim::rigVizUrdf(sim.scenario(), sim.robot()).c_str(), stdout);
    return 0;
  }
  std::string sdf = stride_sim::worldSdf(name, seed, stride::synth::makeScenario(name, seed));
  const std::string key = "<seed>" + std::to_string(seed) + "</seed>";
  sdf.replace(sdf.find(key), key.size(), key + "<start_delay>" + std::to_string(delay) +
    "</start_delay><loop>" + (loop ? "true" : "false") + "</loop>");
  std::fputs(sdf.c_str(), stdout);
  return 0;
}
