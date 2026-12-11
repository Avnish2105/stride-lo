# stride_lio_example: a LiDAR-inertial backend on top of STRIDE

An example GTSAM backend that fuses an IMU (preintegration) with STRIDE's IMU-free relative-pose
factors (`stride_msgs/LoFactor`). It is the consumer STRIDE is designed for
([docs/INTEGRATION.md](../../docs/INTEGRATION.md): "your backend fuses its own IMU"), built so it
can be compared with FAST-LIO2 using the same Livox Mid-360 IMU.

## Why the IMU lives here and not in the factor
STRIDE's factor carries LiDAR information only (rule 1 in [CONTRIBUTING.md](../../CONTRIBUTING.md)). Its gyro use is limited to
deskewing, seeding, and a check that can only reject. So the factor can be fused with **any**
inertial model without counting the IMU twice: the backend owns the IMU noise model, the bias
states and the gravity direction. If the factor contained IMU information, a backend that also
integrates the IMU would count it twice and become overconfident. This package shows the
intended split: STRIDE answers "how did the base move between node i and node j, from LiDAR
alone, with which Σ", and the backend adds the IMU (and, optionally, leg odometry).

## Graph
| element | what |
|---|---|
| state per node k | `X(k)` Pose3 of the IMU frame (`livox_imu`) in a gravity-aligned world (z up, yaw 0 and position 0 at init), `V(k)` world velocity, `B(k)` `imuBias::ConstantBias` |
| IMU | `CombinedImuFactor(k-1, k)`, preintegrated over exactly `[t_k-1, t_k]` (boundary sample intervals are split and linearly interpolated), `PreintegrationCombinedParams::MakeSharedU(g)` |
| LiDAR | every usable LoFactor becomes `BetweenFactor<Pose3>(X(i), X(j))` through `stride_gtsam::toBetweenFactor(msg, X(i), X(j), imu_T_base)`: `T = E T_ij E⁻¹`, `Σ = Ad(E) Σ Ad(E)ᵀ` (E = `imu_T_base`). `ChainTracker` drops STALE/OUT_OF_ORDER; a non-SPD Σ is dropped. A chain break needs nothing special: no factor connects two chains, so the IMU factors bridge them |
| legs (optional) | relative `/bridge/odom` base motion between consecutive nodes (poses interpolated at node times), re-expressed in the IMU frame like the LO factors, diagonal σ per 0.1 s scaled with dt |
| init | at the first node that a usable factor starts at: roll/pitch from the mean accelerometer over the previous 0.5 s, yaw 0, position 0, velocity 0 (σ 0.5 m/s), gyro bias = mean gyro if the window is still (STRIDE starts after a standstill INIT) |
| solver | `IncrementalFixedLagSmoother` (lag 3 s, keyed by node time), single-threaded, deterministic. A solver exception restarts a fresh smoother at the newest node with weak priors (counted in `restarts`) |

Outputs per node:
- **causal**: the estimate right after the first update that includes the LoFactor ending at the
  node; if none has arrived by the time `causal_wait_nodes` (3) newer nodes exist, the estimate
  at that moment (IMU-only for that node). This is what a live consumer would have had.
- **smoothed**: the estimate when the node leaves the fixed-lag window (and the final estimate
  at the end of the data).

## Frames and time
- `imu_T_base` comes from `/tf_static` (`lookupTransform(imu_frame, base_frame)`). Output poses
  are in the base frame: `T_w_base = T_w_imu · imu_T_base`.
- Node times are the `NodeRequest` stamps (raw IMU stamps; STRIDE answers exactly at them, in the
  LiDAR clock). An IMU sample with raw stamp `t_raw` is at `t_raw + imu_time_offset` in that
  clock. This is the same shift STRIDE applies (`imu.time_offset`, -0.0095 s on GrandTour). A node is
  created once the shifted IMU covers its time.

## Running offline
```bash
ros2 run stride_lio_example lio_offline --bag BAG \
    --stride STRIDE_OUT_BAG --out OUT [--legs] [options]
```
Inputs: `/livox/imu`, `/tf_static` (and `/bridge/odom` with `--legs`) from the original bag;
`/stride_lo/factor`, `/stride_lo/node_request` from the STRIDE output bag (lo_replay). Messages are
merged by arrival time: sensor stamps for the IMU, legs and requests, `stamp_j + --lo-latency`
(0.1 s) for factors. lo_replay logs a factor at `stamp_j`, but the factor only exists once the scan
holding `stamp_j` is complete. The latency only decides when a node without a factor is given up
on; it does not change the estimates. Outputs: `<prefix>.tum` (causal, 9th column = smoother
epoch), `<prefix>_smoothed.tum`, `<prefix>.timing.csv` (ms per smoother update),
`<prefix>.stats.json` (parameters, counts, drop reasons), `<prefix>.states.csv` with `--states`
(velocity and biases). The same inputs always give byte-identical `.tum`, `_smoothed.tum` and `.stats.json`.

### Parameters (`lio_offline` flag / ROS parameter / default)
| flag | ROS parameter | default | meaning |
|---|---|---|---|
| `--gravity` | `gravity` | 9.81 | m/s² |
| `--acc-noise` | `acc_noise` | 0.3162 | accelerometer white noise density, m/s²/√Hz (FAST-LIO mid360 `acc_cov` 0.1 → √) |
| `--gyro-noise` | `gyro_noise` | 0.3162 | gyro density, rad/s/√Hz |
| `--acc-bias-rw` | `acc_bias_rw` | 0.01 | m/s³/√Hz |
| `--gyro-bias-rw` | `gyro_bias_rw` | 0.01 | rad/s²/√Hz |
| `--integration-cov` | `integration_cov` | 1e-8 | preintegration integration covariance |
| `--imu-time-offset` | `imu_time_offset` | -0.0095 | s, `t = t_raw + offset` |
| `--no-low-confidence` | `accept_low_confidence` | accept | drop LOW_CONFIDENCE factors |
| `--robust` | `robust` | none | none / huber / cauchy on LO factors |
| `--robust-k` | `robust_k` | 1.345 | kernel width (whitened) |
| `--cov-scale` | `cov_scale` | 1.0 | multiplies Σ_LO |
| `--legs` | `use_legs` | off | leg-odometry factors |
| `--leg-sigma-trans` | `leg_sigma_trans` | 0.01 | m per 0.1 s |
| `--leg-sigma-rot` | `leg_sigma_rot` | 0.0035 | rad per 0.1 s |
| `--leg-max-gap` | `leg_max_gap` | 0.2 | s, no leg factor across a longer odometry gap |
| `--init-window` | `init_window` | 0.5 | s |
| `--no-init-gyro-bias` | `init_gyro_bias` | on | gyro bias prior mean = mean gyro at init |
| `--prior-sigma-tilt` / `-vel` / `-acc-bias` / `-gyro-bias` | `prior_sigma_*` | 0.01 / 0.5 / 0.1 / 0.01 | init priors |
| `--lag` | `lag` | 3.0 | s |
| `--relin-threshold` | `relinearize_threshold` | 0.01 | iSAM2 |
| `--iterations` | `iterations` | 1 | smoother updates per event |
| `--causal-wait-nodes` | `causal_wait_nodes` | 3 | IMU-only causal output after this many newer nodes |
| `--lo-latency` | (live: real arrival) | 0.1 | s, offline factor arrival = stamp_j + latency |

### GrandTour results (DECISIONS I50–I52)
Measured on 2026-12-06 with STRIDE's earlier 30 s map, before the persistent map became the
default. Current STRIDE-alone numbers are in [docs/benchmarks.md](../../docs/benchmarks.md).

The defaults are FAST-LIO-like and are **not** the best setting on ANYmal + Mid-360. The
accelerometer has 0.15-0.45 m/s² low-frequency errors during locomotion (vibration at a 200 Hz
output rate) and clips at ±4 g on rough terrain; STRIDE's Σ was conservative then (mean NEES ~1.3;
the table below predates the I73 recalibration, after which `--cov-scale 1` is best: tier-C ATE
0.168 m vs 0.212 m for the old Σ at 0.25, 25 tuning missions).
A tightly weighted accelerometer (or tight legs) therefore pulls the translation away from the
better LO chain. Selected on 25 tuning missions, confirmed on
6 held out, scored on all 31 clean-GT missions (medians; raw ATE = rigid Umeyama; bridged ATE = STRIDE's gaps
filled with the robot estimator):

| variant | flags | raw ATE m | bridged ATE m | 0.1 s mm | diverged |
|---|---|---|---|---|---|
| Livox IMU (headline) | `--acc-noise 3 --cov-scale 0.25` | 0.296 | 0.302 | 15.2 (smoothed 10.7) | 0 |
| + legs (ablation) | `--acc-noise 10 --legs --leg-sigma-trans 0.2 --leg-sigma-rot 0.05` | 0.230 | 0.271 | 10.9 | 0 |
| STRIDE factors alone | – | 0.310 | 0.441 | 10.7 | 0 |
| FAST-LIO2 (same Livox IMU) | published mid360.yaml | 0.232 | 0.235 | 11.3 | 4 |

The backend closes STRIDE's coverage gaps (bridged ATE 21 % lower than the factor chain, geo-mean,
better on 21/31 missions) and never diverges, but on the 27 missions where FAST-LIO2 does not
diverge FAST-LIO2 still has the lower ATE on 20: the remaining error is long-term heading drift,
which an IMU without a magnetometer cannot observe. The launch
file uses the headline values.

## Running live
```bash
ros2 launch stride_ros stride_lo.launch.py robot:=default requests:=true \
    config:=src/stride_ros/config/anymal_d_grandtour.yaml use_sim_time:=true
ros2 launch stride_lio_example lio_example.launch.py use_sim_time:=true [use_legs:=true]
ros2 bag play BAG --clock --qos-profile-overrides-path tf_static_qos.yaml \
    --topics /livox/lidar /livox/imu /tf_static /bridge/odom
# tf_static_qos.yaml:  /tf_static: {durability: transient_local, reliability: reliable, history: keep_all}
```
Without the QoS override, rosbag2 offers `/tf_static` as volatile and the node waits for
`imu_T_base` forever. STRIDE configures only once sim time runs, and then needs a 1 s standstill to
leave INIT. A bag that starts walking within its first seconds (e.g. ARC-2) produces no factors
until the next standstill. A 85 s SPX-3 smoke test produced 545 factors and 582 odometry messages,
and every factor was used.
`lio_node` publishes a `NodeRequest` every `node_period` (0.1 s) on an IMU stamp to
`/stride_lo/node_request`, plus `~/odometry` (`nav_msgs/Odometry`, base frame, causal node
estimates, base twist from the IMU state) and `~/path`. `publish_graph_odom:=true` adds
`~/graph_odom` for STRIDE's `topics.graph_odom` (translation seed). It is off by default: this
estimate already contains STRIDE's own factors, so feeding it back is a loop. The seed is gated
and only seeds, but STRIDE's optional translation consistency check (I49) would partly compare
STRIDE with itself. On GrandTour, STRIDE takes the robot's independent `/bridge/odom` instead.
