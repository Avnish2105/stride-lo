# GrandTour benchmark (library-neutral)

Real Livox Mid-360 data on ANYmal D with 6-DoF ground truth from the
[GrandTour dataset](https://grand-tour.leggedrobotics.com) (ETH RSL, arXiv 2602.18164). It is used
to (1) tune STRIDE on a real sensor (docs/TUNING.md) and (2) compare odometry libraries on the
same missions with the same metrics. Status: tooling done; mission list and results are pending
the data download (docs/PLAN.md).

## Layout: any library joins by dropping in a TUM file
```
data/grandtour/bench/<mission>/gt.tum                 ground truth, base frame
data/grandtour/bench/<mission>/<method>.tum           a method's trajectory, base frame
data/grandtour/bench/<mission>/<method>.timing.csv    optional, per-scan time [ms]
data/grandtour/bench/<mission>/<method>.extra.json    optional, method-specific metrics
```
TUM is `t x y z qx qy qz qw` (t in s), which is also GrandTour's submission format.
Then score everything:
```bash
ros2 run lo_tools benchmark.py data/grandtour/bench     # writes BENCH.md + bench.json there
```
Metrics: ATE RMSE (rigid Umeyama alignment, no scale) and rotation ATE; RPE % and °/m over 10 /
50 / 100 m GT segments; coverage (the share of the GT time span that has an estimate); timing
median / p99. STRIDE adds factor NEES, false accepts and availability through `stride.extra.json`.
The math lives in `src/lo_tools/scripts/trajmath.py`, is shared with `evaluate.py`, and has unit
tests (`test_trajmath`).

## Fairness rules
- Same missions, same time windows (`missions.yaml`), same GT, same base frame.
- Express every trajectory in the base frame with `to_tum.py --body-frame <its frame>`, which uses
  the bag's `/tf_static`. Never fit a per-method extrinsic.
- Give each library its own published default config for the Mid-360, and record the config
  file and version next to its results.
- Measure timing on the same machine, one job at a time, and note the machine.

## Recipes
GT and STRIDE (after `grandtour_convert.py`, see docs/TUNING.md):
```bash
ros2 run lo_tools bag_suite.py data/grandtour/suite data/grandtour/ros2/<mission> \
    --config src/lo_ros/config/anymal_d_grandtour.yaml --requests-imu /livox/imu --request-rate 10 \
    --gt /ground_truth/odom --keep
ros2 run lo_tools to_tum.py data/grandtour/suite/<mission> /ground_truth/odom  $B/<mission>/gt.tum
ros2 run lo_tools to_tum.py data/grandtour/suite/<mission> /stride_lo/odometry $B/<mission>/stride.tum
cp data/grandtour/suite/<mission>.summary.json $B/<mission>/stride.extra.json  # timing; add eval.json keys
```
GrandTour's own estimators (already in the bags, no install needed):
```bash
ros2 run lo_tools to_tum.py <bag> <estimator odometry topic> $B/<mission>/<name>.tum --body-frame <its frame>
```
FAST-LIO2 (run on the converted bag with its Mid-360 config, record `/Odometry`):
```bash
ros2 run lo_tools to_tum.py <recorded bag> /Odometry $B/<mission>/fastlio2.tum --body-frame <FAST-LIO body frame>
```
KISS-ICP (LiDAR only, writes TUM poses of the LiDAR frame):
```bash
kiss_icp_pipeline --topic /livox/points <ros2 bag>      # then take its *_tum.txt poses
ros2 run lo_tools to_tum.py <converted bag> <poses_tum.txt> $B/<mission>/kiss_icp.tum --body-frame <lidar frame>
```
(`$B` = `data/grandtour/bench`.) Fill `missions.yaml` and the topic and frame names after the
first download is inspected.
