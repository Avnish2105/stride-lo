# Quick start

From a fresh clone to STRIDE factors on sample data in about five minutes. The host needs only
Docker. Everything below runs inside the development container.

## 1. Build and test

```bash
git clone https://github.com/Avnish2105/stride-lo && cd stride-lo
scripts/dc build dev                       # the container image (ROS 2 Jazzy + dependencies)
scripts/dc run --rm dev bash               # a shell in it; the commands below run there
scripts/build.sh
scripts/test.sh --quick                    # unit, allocation and determinism tests, ~15 s
source install/setup.bash
```

## 2. Get sample data

```bash
scripts/get_sample_data.sh                 # synthetic bag, generated locally: data/sample/room
```

The sample is an emulated Livox Mid-360 rig in a furnished room. It contains IMU, joint states
and exact ground truth, in the real drivers' message types. `--hilti` also downloads one real
handheld sequence (Hilti 2022 exp14, Hesai XT32, 6 GB, licensed for non-commercial use).

## 3. Replay offline and score it

`lo_replay` runs the node's pipeline on a bag as fast as the CPU allows. It is deterministic:
the same bag always gives the same output hash.

```bash
ros2 run stride_tools lo_replay --bag data/sample/room --robot anymal_c --out data/sample/room_out \
  --requests-from /estimator/odometry_keyframe --request-latency 0.005 --gt /ground_truth/odom
ros2 run stride_tools evaluate.py data/sample/room_out
```

Expect about 1350 factors, RPE below 0.1 %, mean NEES between 1 and 2, `false accepts 0`, and
availability above 0.99. `--requests-from` stands in for a backend that asks for a factor at each
of its graph nodes (request mode). Without it, STRIDE emits keyframe factors on its own.

## 4. Run the ROS node

```bash
ros2 launch stride_ros stride_lo.launch.py robot:=anymal_c use_sim_time:=true      # + RViz
ros2 bag play data/sample/room --clock 100                                         # second shell
```

The node configures as soon as `/tf_static` arrives, initialises after 1 s of standstill, and then
publishes:
- `/stride_lo/factor` (`stride_msgs/LoFactor`): relative pose, 6×6 Σ, health, degenerate
  directions;
- `/stride_lo/odometry`: debug odometry for RViz;
- `/diagnostics`.

`rviz:=false` runs it headless.

To see Σ react to a scene that cannot be observed, generate the corridor scene used for the
README animation:

```bash
ros2 run stride_tools stride_synth_bag demo data/sample/demo --seed 1
```

## 5. Use it in your estimator

- **Your own robot:** start from
  [`robot_template.yaml`](https://github.com/Avnish2105/stride-lo/blob/main/src/stride_ros/config/robot_template.yaml)
  and a sensor preset (`sensor:=livox_mid360 | ouster_os1 | velodyne_vlp16 | hesai_xt32`). See
  [Integration §2](INTEGRATION.md#2-inputs).
- **Consuming factors:**
  - in a factor graph, Ceres or your own solver: `stride_factor`, header-only, Eigen only;
  - in an EKF such as robot_localization: the `twist_bridge` node.

  See [Integration §5](INTEGRATION.md#5-consuming-factors).
- **No IMU:** LiDAR-only mode, see [Integration §2.2](INTEGRATION.md#22-no-imu-lidar-only-mode).
- **Tuning on real data:** [Tuning](TUNING.md).
