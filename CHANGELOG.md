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
- Fewer LOSTs on legged data (GrandTour, 31 missions: 10 -> 5, chain breaks 4 -> 3, false
  accepts unchanged): a scan rejected for seed deviation is kept when LO's own velocity predicts
  it, as fallback-seeded (`integrity.seed_dev_lo_check`, on by default). After a reject, the gyro
  limit grows with the gap Σ (`integrity.gyro_gap_scale`, needs `cov.gap_rot_deg_per_s` > 0).
  New synthetic fault `gyro_spike` in the fault suite.
- A rejected scan re-bins the map when the voxel size has drifted (`voxel.rebin_on_reject`, on
  by default): GrandTour chain breaks 3 -> 2. The fault suite also runs with the gap terms set.
- `lo_replay --scan-log`: registration point count and orientation-rejected count.
- `lo_replay --scan-log`: per-scan reject reason, state, chain id, and the solve's and seed's
  motion since the last accepted scan.
- `stride_factor`: header-only, Eigen-only helpers to use a `LoFactor` in any estimator:
  message to Eigen with validity checks, frame change, square-root information, the SE(3)
  between residual (templated for Ceres autodiff, equal to GTSAM's), twist with covariance for
  EKFs, and the `ChainTracker` (moved here from `stride_gtsam`, which re-exports it).
- `twist_bridge` node (`stride_ros`, launch argument `twist_bridge:=true`): `LoFactor` to
  `TwistWithCovarianceStamped` for robot_localization or another EKF, with an example
  `examples/robot_localization/ekf.yaml`.
- LiDAR-only mode for robots without an IMU (`imu.enabled: false`, launch argument
  `lidar_only:=true`): constant-velocity deskew and seed, the map keeps growing, factors are
  flagged `FLAG_LIDAR_ONLY` (new, 32768) with a calibrated wider Σ, and no factor is emitted
  across a gap along a direction LiDAR could not observe. Before, a missing IMU was treated as
  a lost one on every scan (all factors LOW_CONFIDENCE, map frozen).
- `sensor_msgs/PointCloud2` input (`topics.lidar_type: pointcloud2`) for spinning LiDARs and
  Livox in PointCloud2 mode. The per-point time field and its unit are detected
  (`pointcloud2.time_field`, `pointcloud2.time_unit` override them). Unusable clouds are
  dropped and reported in `/diagnostics`.
- Sensor presets in `stride_ros/config/sensors/`: `livox_mid360`, `ouster_os1`,
  `velodyne_vlp16`, `hesai_xt32`. Select one with the launch argument `sensor:=` or with
  `lo_replay --sensor`.
- `livox_ros_driver2` is now optional. Without it, `stride_ros` and `stride_tools` build for
  PointCloud2 input only, and `stride_sim` is skipped.
- `knn.line_ratio`: drops points whose neighbourhood lies along a single scan line, set to 0.3 in
  the spinning-LiDAR presets. The core default is 0, so Mid-360 output is unchanged.
- Synthetic 32-beam spinning LiDAR (`<scenario>@spinning`). The fault suite and the
  allocation test also run on it. `stride_synth_bag --lidar-format pointcloud2` writes such bags.
- Public documentation: `CONTRIBUTING.md`, `docs/benchmarks.md`, `docs/development.md`,
  this changelog, citation metadata, issue and pull-request templates.
- Parameter reference `docs/parameters.md`: user vs expert parameters, generated from the
  schema (`scripts/gen_parameters_doc.sh`; a test fails when it is out of date).
- `docs/limitations.md`: known limitations with their causes and workarounds.
- Compute presets in `stride_ros/config/compute/` (launch argument `compute:=`,
  `lo_replay --compute`): `jetson_orin` turns the 1 km persistent map off (peak memory
  597 → 256 MB, 5–9 % more drift; DECISIONS I69).
- CI: a fast pull-request gate (quick tests, end-to-end replay determinism
  `scripts/check_determinism.sh`, consumer check, clang-tidy); nightly full suite on x86 and
  arm64 and an experimental Humble build; sanitizers nightly; soak weekly.

### Fixed
- The git SHA in the node's log, `/diagnostics` and the black box is now refreshed on every
  build. Before, it was read only when CMake configured the package, so it went stale.
- `lo_replay --arrival stamp` now delivers a scan at the end of its period. Arrival at the last
  valid return made a spinning LiDAR's scan-to-scan jitter look like clock skew (Hilti 2022:
  14 % of scans rejected; DECISIONS I68).
- Corridor exit: the first factors after a degenerate stretch could be confidently wrong when the
  solve snapped the accumulated drift onto the end wall (synthetic `demo` scene: NEES 68). Σ now
  covers that correction along the formerly degenerate direction for 2 s
  (`cov.post_degenerate_time`, `cov.post_degenerate_scale`; DECISIONS I66). GrandTour: 23 of 31
  missions bit-identical, accuracy unchanged.

## Development history before the first release

- Pipeline: deskew, coarse-to-fine GICP, degeneracy, NEES-calibrated covariance, health
  state machine, request and overlap emit modes, lifecycle node, supervisor, black box.
- 1 km persistent map, witness feedback and moving-object re-solve (on by default).
- Twist seed fallback and shape-adaptive point covariance (on by default).
- Benchmarks on GrandTour, RTK-SLAM and simulation (`docs/benchmarks.md`).
- Hilti SLAM Challenge 2022 benchmark (`benchmarks/hilti2022`): download, conversion, STRIDE vs
  FAST-LIO2 vs KISS-ICP on a handheld Hesai XT32; shared runners in `benchmarks/common`.
- `evaluate.py --gyro-bag`: factor rotation scored against ground truth at its own stamps,
  bridged with the gyro, for low-rate ground truth of fast motion.
- `hesai_xt32` preset validated on recorded data, with its own rotation Σ terms (DECISIONS I67).
- Documentation site (mkdocs-material, `mkdocs.yml`, GitHub Pages workflow `docs.yml`), a quick
  start (`docs/quickstart.md`, `scripts/get_sample_data.sh`) and the README animation, rendered from
  a replay of the synthetic `demo` scene (`scripts/demo_gif.sh`).
