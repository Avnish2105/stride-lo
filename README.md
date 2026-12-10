# stride-lo

[![CI](https://github.com/Avnish2105/stride-lo/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Avnish2105/stride-lo/actions/workflows/ci.yml)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg)](https://docs.ros.org/en/jazzy/)

**Integrity-checked LiDAR odometry factors for your own state estimator.**

![STRIDE on the synthetic demo scene: a featureless corridor between two rooms](docs/media/demo.gif)

*Synthetic scene (`scripts/demo_gif.sh`): in the 70 m featureless corridor the along-axis position is
unobservable, so STRIDE marks its factors DEGRADED and widens Σ along that axis (orange); the
actual error (black) stays inside the claimed 3σ throughout.*

STRIDE turns a LiDAR into a stream of relative-pose measurements for
the estimator you already run, whether a factor graph or a filter. Each measurement carries a
calibrated 6×6 covariance, a health value and the directions the scene cannot observe. It
contains no IMU information, so your backend can fuse its own IMU, legs, wheels or cameras
without double counting. STRIDE is built to be **never confidently wrong**. When a check fails,
it drops the factor or widens Σ in the doubtful directions. It never emits a tight wrong
measurement.

ROS 2 Jazzy · C++17 · CPU-only (2 threads) · x86 and arm64 (Jetson Orin) · Apache-2.0

**Sensors:** Livox Mid-360 (CustomMsg; validated on real data) and any LiDAR that publishes
`sensor_msgs/PointCloud2` with per-point time. That includes Ouster, Velodyne, Hesai, and Livox in
PointCloud2 mode, each with a preset in
[`config/sensors/`](src/stride_ros/config/sensors/). The Hesai XT32 preset is validated on a
recorded handheld dataset (Hilti 2022); the Ouster and Velodyne presets are tested only in
simulation so far: if you have one of these sensors, a
[validation report](https://github.com/Avnish2105/stride-lo/issues/new?template=sensor_validation.yml)
helps. See [INTEGRATION §2.1](docs/INTEGRATION.md#21-sensors).

## What you get

- **`stride_msgs/LoFactor`**: `T_ij` between two of *your* node times (base frame), a 6×6 Σ in
  `[rx ry rz tx ty tz]` order (right perturbation, GTSAM `Pose3` convention), health
  (`OK` / `DEGRADED` / `LOW_CONFIDENCE`), degenerate directions, chain id and reason flags.
- Node times on request (`stride_msgs/NodeRequest`): the scan is deskewed to exactly your
  timestamp. Alternatively, an overlap-based keyframe mode.
- The pipeline:
  - continuous-time deskew;
  - coarse-to-fine GICP on a 1 km persistent map with moving-object handling;
  - Hessian degeneracy detection;
  - NEES-calibrated covariance;
  - a health state machine (INIT / TRACKING / DEGRADED / LOST / RECOVERING).
- Use it in any estimator: `stride_factor` (header-only, Eigen only) converts a factor for a
  graph, Ceres or your own solver, and `twist_bridge` turns factors into velocities with
  covariance for an EKF such as robot_localization ([INTEGRATION §5](docs/INTEGRATION.md#5-consuming-factors)).
- No IMU? A LiDAR-only mode with its own calibrated Σ
  ([INTEGRATION §2.2](docs/INTEGRATION.md#22-no-imu-lidar-only-mode)).
- Production hardening:
  - a lifecycle node and supervisor, watchdogs and a black-box recorder;
  - zero heap allocations per scan;
  - bit-identical deterministic replay;
  - a synthetic fault suite in CI.

| | FAST-LIO2 | KISS-ICP | STRIDE |
|---|---|---|---|
| Output | fused pose (LiDAR + IMU) | LiDAR-only pose | relative-pose factors for *your* estimator |
| IMU in the output | yes | no | no (gyro only deskews, seeds and rejects; optional) |
| Covariance | not calibrated | none | NEES-calibrated, inflated along unobservable axes |
| Integrity signal | none | none | per-factor health, reason flags; failed checks drop the factor or widen Σ |

## Results

The full tables, methods and known losses are in [docs/benchmarks.md](docs/benchmarks.md).

| Dataset | STRIDE | Reference |
|---|---|---|
| GrandTour, 31 real ANYmal D missions (Mid-360) | ATE 1.06× FAST-LIO2's (geo-mean per mission); 0.1 s error 5.8 mm (FAST-LIO2 11.3 mm); 0 diverged (FAST-LIO2: 4); 0 false accepts | FAST-LIO2, published config |
| Hilti 2022, handheld Hesai XT32 (2 sequences) | 0.1 s error 7.6 / 10.8 mm (FAST-LIO2 9.2 / 15.5 mm); 1 false accept in 1324 factors (GT-anchored); trajectory ATE behind FAST-LIO2 (LOSTs break the chain) | FAST-LIO2 and KISS-ICP, published configs |
| RTK-SLAM, handheld Mid-360 (construction sequences) | 0.242 / 0.065 m checkpoint RMSE | FAST-LIO-SAM 0.220 / 0.089 m |
| Synthetic fault suite (13 scenarios, 11 faults) | 0 false accepts | – |

STRIDE has been validated on recorded real data and in simulation. It has not yet run live on a
robot in the field, and Jetson Orin timing on real scans is still open. The known limitations
(one false accept on Hilti Exp18, LOSTs, chain breaks in raw trajectories, sky-limited Mid-360
scans) are listed with their causes in [docs/limitations.md](docs/limitations.md).

## Quick start

The host needs only Docker:

```bash
git clone https://github.com/Avnish2105/stride-lo && cd stride-lo
scripts/dc build dev
scripts/dc run --rm dev scripts/build.sh
scripts/dc run --rm dev scripts/test.sh --quick
```

Try it without any data: a simulated rig (generated Mid-360 scans, IMU and ground truth),
STRIDE, a demo GTSAM backend and RViz:

```bash
scripts/screen start && export DISPLAY=:99        # in the container; view at http://localhost:6080
ros2 launch stride_sim sim.launch.py scenario:=crowd gazebo:=false
```

Or replay a sample bag offline and score it in a minute: [docs/quickstart.md](docs/quickstart.md).

Then wire it into your own estimator by following [docs/INTEGRATION.md](docs/INTEGRATION.md),
starting from the robot template
[`src/stride_ros/config/robot_template.yaml`](src/stride_ros/config/robot_template.yaml) and the
out-of-tree consumer [`examples/minimal_backend`](examples/minimal_backend).

## Run

```bash
# on the robot (rviz:=false when headless), or with ros2 bag play --clock and use_sim_time:=true
ros2 launch stride_ros stride_lo.launch.py robot:=anymal_c requests:=true
ros2 launch stride_ros stride_lo.launch.py robot:=anymal_c requests:=true rviz:=false
# a demo GTSAM backend: graph nodes every 100 ms on IMU stamps, answered by STRIDE
ros2 launch stride_gtsam graph_demo.launch.py imu_topic:=/imu/data
# a recorded bag, live: play it with its clock next to the node (RViz on by default)
ros2 bag play BAG --clock &
ros2 launch stride_ros stride_lo.launch.py robot:=anymal_c use_sim_time:=true
# live synthetic rig; defaults: gazebo:=true gui:=true rviz:=true lo:=true
ros2 launch stride_sim sim.launch.py scenario:=crowd record:=true
ros2 launch stride_sim sim.launch.py scenario:=crowd gazebo:=false rviz:=false   # fully headless
```

Launch arguments: `stride_lo.launch.py` takes `robot` (`anymal_c | stride_rig | default`),
`sensor` (a preset in `config/sensors/`), `compute` (`jetson_orin` for small computers),
`config`, `use_sim_time`, `lidar_only`, `twist_bridge`, `requests`, `supervisor`, `log_level`, `rviz`, `respawn` (crash
respawn, default true); `sim.launch.py` takes
`scenario`, `seed`, `gazebo`, `gui`, `rviz`, `lo`, `record`, `rate`.

## Evaluate

```bash
# offline, deterministic: run the pipeline over a bag (requests at 10 Hz on IMU stamps)
ros2 run stride_tools lo_replay --bag BAG --robot ROBOT --out out \
    --requests-imu /livox/imu --request-rate 10 --gt GT_TOPIC
ros2 run stride_tools evaluate.py out --gt GT_TOPIC        # RPE, NEES, false accepts, availability
ros2 run stride_tools bag_suite.py results BAG1 BAG2 ...    # one table over a set of bags
ros2 run stride_tools benchmark.py BENCH_DIR                # compare methods from TUM files
```

## Documentation

| | |
|---|---|
| [INTEGRATION.md](docs/INTEGRATION.md) | inputs, outputs, factor semantics, consuming factors in a backend, new-robot checklist |
| [TUNING.md](docs/TUNING.md) | bringing it up on a new robot: frames, time offsets, κ, degeneracy, Jetson |
| [parameters.md](docs/parameters.md) | every parameter: user vs expert, default, range, meaning |
| [limitations.md](docs/limitations.md) | known limitations: what fails, why, and what to do about it |
| [benchmarks.md](docs/benchmarks.md) | GrandTour, Hilti 2022, RTK-SLAM and simulation results, with methods and known losses |
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | packages, the life of one scan, state machine, where to change what |
| [DESIGN.md](docs/DESIGN.md) | the specification |
| [DECISIONS.md](docs/DECISIONS.md) | design decisions and their reasons (the `D#` / `I#` ids cited in the code) |
| [development.md](docs/development.md) | build, tests, dev container, simulator, tools |

## Layout

| Path | |
|---|---|
| `src/stride_core` | the pipeline: ROS-free C++17 (Eigen, Sophus, small_gicp, OpenMP) |
| `src/stride_msgs` | `LoFactor`, `NodeRequest` |
| `src/stride_ros` | lifecycle node, supervisor, configs, launch files |
| `src/stride_gtsam` | reference consumer: `LoFactor` → `BetweenFactor<Pose3>`, demo iSAM2 backend |
| `src/stride_lio_example` | example LiDAR-inertial GTSAM backend built on STRIDE factors |
| `src/stride_synth`, `src/stride_sim` | ROS-free synthetic simulator and fault suite; Gazebo rig |
| `src/stride_tools` | deterministic replay, evaluation, fault injection, benchmark scoring |
| `src/third_party/small_gicp` | vendored upstream, unmodified (patches in `patches/`) |

## Contributing and citing

See [CONTRIBUTING.md](CONTRIBUTING.md) for the hard rules every change keeps and how to test.
Changes are listed in [CHANGELOG.md](CHANGELOG.md). If you use stride-lo in research, cite it
with [CITATION.cff](CITATION.cff) (GitHub's "Cite this repository" button).

## License

Apache-2.0. small_gicp is MIT.
