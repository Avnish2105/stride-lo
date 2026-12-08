# RTK-SLAM dataset benchmark (handheld Livox Mid-360, surveyed checkpoints)

Real Mid-360 data with checkpoint ground truth from the University of Stuttgart
[RTK-SLAM dataset](https://rtk-slam-dataset.github.io/) (Zhang et al., ISPRS 2026, arXiv
2604.07151, CC BY 4.0). The sensor is a handheld rig: Mid-360 with its internal IMU, a camera and an
RTK receiver. Four sequences cover 64 min and 2.4 km. Construction 1 and 2 run from outdoors into an
indoor hall. Stadtgarten 1 and 2 are walks through an outdoor park.

Ground truth is 87 surveyed checkpoints (better than 1 cm, UTM 32N) with the time each one was
visited. There is no continuous 6-DoF trajectory, so this benchmark has no RPE, NEES or
false-accept scoring. The metric is position RMSE at the checkpoints after one rigid (SE3)
alignment, the dataset's "SE3" column. Its unaligned "Offline" column needs a global (GNSS) frame,
which a GNSS-free and IMU-free odometry front end does not have.

## Results (2026-12-03, x86 laptop, 2 threads)

SE3 checkpoint RMSE [m]. The baselines are the dataset's shipped trajectories, re-scored with the
official `eval.py`, which reproduces the published table. FAST-LIO-SAM and OKVIS2-X are full
SLAM/VIO systems (loop closure, visual-inertial fusion). STRIDE is drift-only LiDAR odometry with no
IMU in its estimate and no loop closure.

| sequence | FAST-LIO-SAM | OKVIS-LVIG | OKVIS-VIG | **STRIDE** | STRIDE segment RMSE (checkpoints) | STRIDE, skew check off | avail. | LOSTs | t_med / p99 ms |
|---|---|---|---|---|---|---|---|---|---|
| Construction 1 (0.48 km) | 0.220 | 0.227 | 0.579 | **0.242** | 0.191 (13/16) | 0.249 (segm. 0.059) | 0.964 | 8 | 6.3 / 13.8 |
| Construction 2 (0.39 km) | 0.089 | 0.081 | 0.511 | **0.065** | 0.058 (14/16) | 0.062 | 0.970 | 2 | 6.4 / 14.8 |
| Stadtgarten 1 (1.04 km) | 0.065 | 0.060 | 0.185 | **2.997** | 0.751 (24/36) | 2.924 | 0.895 | 21 | 6.5 / 18.0 |
| Stadtgarten 2 (0.46 km) | 0.077 | 0.080 | 0.831 | **5.367** | 0.050 (8/19) | 2.088 | 0.951 | 16 | 6.1 / 16.9 |

- **Construction (indoor/outdoor hall):** STRIDE matches or beats the SLAM baselines. Seq. 2 is
  the best of all methods (0.065 m against 0.089 m for FAST-LIO-SAM).
- **Stadtgarten (park):** most legs between checkpoints are accurate to a few cm, but the global
  error is metres. Nearly all of it comes from a few rejection episodes. In each one STRIDE emits no
  factor for 1–4 s, as its integrity rules require, and the debug odometry carries a seed
  prediction through the gap. One wrong carry-over then offsets everything that follows. Example:
  Stadtgarten 1 at 716–720 s, where `residual` rejects (inlier ratio 0.87–0.92) led to
  LOST → RECOVERING → INIT and the carried pose drifted 1.1 m. Over the whole sequence there are
  21 LOSTs, mostly from `residual`, `seed_deviation`, `implausible_motion` and `solver_blowup`
  rejects. In the target system the backend bridges these gaps with its own IMU factors, which a
  standalone odometry score cannot show. *Segment RMSE* approximates it: one fit per unbroken
  stretch (split where the estimate has a dropout longer than max(0.5 s, 5× its median pose
  spacing)), with segments of fewer than 3 checkpoints left out. Read it alongside the checkpoint
  count. Stadtgarten 2 keeps only 8 of 19 checkpoints, which is weak evidence.
- **Clock-skew false positive (finding, core unchanged):** `ClockHealth` estimates LiDAR latency
  from the stamp of the last *valid* point. Outdoors, as the handheld unit tilts up, the end of
  each Mid-360 scan pattern sees sky, so the last valid point moves from about 93 ms to about 75 ms
  into the 100 ms scan. That shifts the latency by about 18 ms, which is above `clock.max_skew`
  = 2 ms, and every scan is rejected `clock_unstable` for about 3 s per event (24–73 scans per
  sequence). A live sensor would show the same thing. Turning the check off (`--set
  clock.check_skew=false`) halves the Stadtgarten 2 error (5.37 → 2.09 m) and lifts the
  Construction 1 segment RMSE (0.191 → 0.059 m). A fix would be to note the LiDAR stamp from the
  raw scan end instead of the valid-point end. That is left open (docs/PLAN.md).
- Timing is over every scan that reached registration (from `lo_replay --verbose`), not the
  summary's last-600-scan window.

## Reproduce

```bash
# 1. eval repo (ground truth, calib, baseline trajectories, official scorer)
git clone https://github.com/Willyzw/rtk-slam-eval data/rtk_slam/eval
# 2. ROS 2 bags from https://huggingface.co/datasets/Willyzw/rtk-slam-dataset (ros2/<seq>/, 71 GB
#    total), then strip the camera (2.3–6.1 GB per sequence):
#    output_bags: [{uri: data/rtk_slam/ros2/<seq>, storage_id: sqlite3,
#                   topics: [/livox/lidar, /livox/imu, /gnss/fix]}]
ros2 bag convert -i data/rtk_slam/raw/<seq> -o convert.yaml
# 3. STRIDE (sequential; --arrival stamp: these bags log scans at their START stamp)
ros2 run lo_tools bag_suite.py data/rtk_slam/suite data/rtk_slam/ros2/<seq> ... \
    --robot default --config src/lo_ros/config/rtk_slam_handheld.yaml \
    --requests-imu /livox/imu --request-rate 10 --arrival stamp --gt /ground_truth/none --keep
ros2 run lo_tools to_tum.py data/rtk_slam/suite/<seq> /stride_lo/odometry data/rtk_slam/bench/<seq>/stride.tum
cp data/rtk_slam/suite/<seq>.summary.json data/rtk_slam/bench/<seq>/stride.extra.json
# per-scan timing: lo_replay ... --verbose > log; keep lines with reg > 0, the "<x>ms" field
#   -> data/rtk_slam/bench/<seq>/stride.timing.csv
# 4. score (imports the shipped baselines; ours matches the official SE3 column within 1 mm)
ros2 run lo_tools rtk_slam_eval.py data/rtk_slam/bench --gt-dir data/rtk_slam/eval/ground_truth \
    --import-baselines data/rtk_slam/eval/trajectories
# official cross-check: trajectories/stride/<seq>/traj_offline.txt (+ any enu_origin.json), then
(cd data/rtk_slam/eval && python3 eval/eval.py)
```

`rtk_slam_handheld.yaml` sets only sensor and rig facts. The IMU is in m/s², not g. The
extrinsics come from `calib/calib.yaml`, because the bags have no `/tf_static`. The self-filter
boxes cover the operator and the handle (DECISIONS I41). Every tuning value stays at its default,
so these numbers measure the current algorithm.
