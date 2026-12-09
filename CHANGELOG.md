# Changelog

All notable changes to stride-lo are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/).

## [Unreleased]

### Changed (breaking)
- Packages renamed from `lo_*` to `stride_*`: `stride_core`, `stride_msgs`, `stride_ros`,
  `stride_gtsam` (was `lo_gtsam_adapter`), `stride_lio_example`, `stride_synth`, `stride_sim`
  and `stride_tools`. C++ namespaces follow: `stride::`, `stride_ros::`, `stride_gtsam::`,
  `stride_lio::`, `stride_sim::`. Include paths are now `stride_core/...` and so on. Message
  types are now `stride_msgs/msg/LoFactor` and `stride_msgs/msg/NodeRequest`, with the same
  fields, so bags recorded with `lo_msgs` types need the old build to read them. Executables
  renamed with their package prefix: `stride_synth_run`, `stride_synth_bag`, `stride_sim_rig`,
  `stride_sim_world`. Node and topic names (`/stride_lo/...`) and all parameters are
  unchanged.

### Added
- Public documentation: `CONTRIBUTING.md`, `docs/benchmarks.md`, `docs/development.md`,
  this changelog, citation metadata, issue and pull-request templates.

## Development history before the first release

- Pipeline: deskew, coarse-to-fine GICP, degeneracy, NEES-calibrated covariance, health
  state machine, request and overlap emit modes, lifecycle node, supervisor, black box.
- 1 km persistent map, witness feedback and moving-object re-solve (on by default).
- Twist seed fallback and shape-adaptive point covariance (on by default).
- Benchmarks on GrandTour, RTK-SLAM and simulation (`docs/benchmarks.md`).
