# STRIDE LiDAR odometry

**Integrity-checked LiDAR odometry factors for your own state estimator.**

![STRIDE on the synthetic demo scene: a featureless corridor between two rooms](media/demo.gif)

STRIDE turns a LiDAR into a stream of relative-pose measurements for the estimator you already
run, whether a factor graph or a filter. Each measurement carries:
- a calibrated 6×6 covariance;
- a health value;
- the directions the scene cannot observe.

It contains no IMU information. Your backend can fuse its own IMU, legs, wheels or cameras
without double counting.

STRIDE is built to be **never confidently wrong**. When a check fails, it drops the factor or
widens Σ in the doubtful directions. In the animation above, the corridor's long axis cannot be
observed. The factors there are marked DEGRADED, their Σ along that axis grows to metres, and the
actual error stays inside the claimed 3σ throughout.

ROS 2 Jazzy · C++17 · CPU-only (2 threads) · x86 and arm64 · Apache-2.0

| | |
|---|---|
| [Quick start](quickstart.md) | build, sample data, offline replay, the ROS node: about five minutes |
| [Integration](INTEGRATION.md) | inputs, frames, sensor presets, outputs, using factors in a graph, Ceres or an EKF |
| [Tuning](TUNING.md) | bringing STRIDE up on your robot and data |
| [Benchmarks](benchmarks.md) | GrandTour, Hilti 2022, RTK-SLAM and simulation against FAST-LIO2 and KISS-ICP |
| [Architecture](ARCHITECTURE.md) | packages, the per-scan data flow, the state machine, where to change what |
| [Design decisions](DECISIONS.md) | every interpretation and default, with the evidence behind it |

Source, issues and releases: [github.com/Avnish2105/stride-lo](https://github.com/Avnish2105/stride-lo).
