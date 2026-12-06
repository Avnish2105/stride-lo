# GrandTour benchmark (library-neutral)

Real Livox Mid-360 data on ANYmal D with 6-DoF ground truth from the
[GrandTour dataset](https://grand-tour.leggedrobotics.com) (ETH RSL, arXiv 2602.18164). It is used
to (1) tune STRIDE on a real sensor (docs/TUNING.md) and (2) compare odometry libraries on the
same missions with the same metrics. Status (2026-12-05): 49 missions converted, benchmark and
STRIDE tuning done (results below; DECISIONS I43–I47).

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

## Update 2026-12-06: current STRIDE, diagnosis, LIO backend (`LIO_REPORT.md`, I50–I52)
The 2026-12-05 table below scored STRIDE at the default config. Re-run with the current
`anymal_d_grandtour.yaml` (`run_stride_v2.sh`, root `data/grandtour/bench_v2`), 31 clean-GT missions, medians:

| method | A cov 0.1 s | A trans 0.1 s [mm] | A rot 0.1 s [°] | A trans 1 s [mm] | B ATE [m] | C ATE [m] | diverged |
|---|---|---|---|---|---|---|---|
| STRIDE (current config) | 0.912 | 10.7 | 0.143 | 16.9 | 0.441 | 0.310 | 0 |
| STRIDE + `lo_lio_example` (Livox IMU) | 0.992 | 15.2 (smoothed 10.7) | 0.143 | 23.5 | 0.302 | 0.296 | 0 |
| STRIDE + `lo_lio_example` + legs | 0.992 | 10.9 | 0.137 | 24.0 | 0.271 | 0.230 | 0 |
| FAST-LIO2 | 0.991 | 11.3 | 0.249 | 52.6 | 0.235 | 0.232 | 4 |

Most of STRIDE's tier-B gap is scoring (factors spanning rejected scans are bridged with the robot
estimator; scored on its own factors STRIDE is 0.262 m); the rest is long-term heading drift that
FAST-LIO2's persistent map anchors. Paired over the 27 missions where FAST-LIO2 does not diverge,
FAST-LIO2 still has the lower ATE on 20. Tools: `diagnose.py`, `lio_sweep.py`, `run_lio.sh`,
`run_stride_variant.sh`, `bench_summary_v2.py`, `paired.py`, live page `lio_dashboard.py`.

## Results (2026-12-05)

### Library comparison (32 clean-GT missions, STRIDE at default config)
Excluded as GT degraded / estimator froze (three-cornered hat): ALB-1, CYN-2, HOEB-1, HOEB-2,
ICE-1, KAEB-2, LEE-1, LMB-2. Medians over missions. Tier A: each method on its own estimates
("wrong" = intervals beyond 5 cm + 5 % / 1°). Tier B: gaps filled with the robot estimator.

| method | A coverage | A trans 0.1 s [mm] | A rot 0.1 s [°] | A wrong 1 s | B RPE10 [%] | diverged |
|---|---|---|---|---|---|---|
| STRIDE | 0.898 | 13.7 | 0.149 | 2.4 % | 1.70 | 0 |
| FAST-LIO2 (Ericsii ros2 @2fffc57, mid360.yaml) | 0.991 | 11.8 | 0.250 | 11.5 % | 2.34 | 4 |
| KISS-ICP (max range 20 m) | 0.997 | 18.5 | 0.628 | 33.9 % | 1.89 | 0 |
| KISS-ICP (default) | 0.997 | 59.6 | 0.846 | 69.0 % | 2.83 | 4 |
| robot estimator only | 1.000 | 8.0 | 0.153 | 4.2 % | 2.32 | 0 |

STRIDE trades coverage (it emits no factor when a check fails) for the lowest share of wrong
1 s intervals; it never diverges, because it never chains through bad scans.
Runners: `run_fast_lio.sh`, `run_kiss_icp.py`.

### STRIDE tuning (`src/lo_ros/config/anymal_d_grandtour.yaml`)
25 clean tuning missions; 6 held out (ARC-2, ARC-3, EIG-1, HEAP-1, SNOW-2, SPX-2). A false accept
is a factor with NEES > 40 (hard rule 2).

| config | tuning FA | tuning mean NEES | tuning avail. | held-out FA | held-out mean NEES | held-out avail. | held-out LOSTs |
|---|---|---|---|---|---|---|---|
| default | 2776 | 8.46 | 0.904 | 446 | 6.48 | 0.905 | 12 |
| graph gate 0.5 + rot floor 0.1° (I45) | 479 | 3.58 | 0.910 | 137 | 2.76 | 0.907 | 5 |
| + condition Σ terms + gyro 1° (I46) | 21 | 1.46 | 0.909 | 5 | 0.98 | 0.906 | 6 |
| + request-time fix + standstill 2 mm (I48) | 11 | 1.44 | 0.930 | 3 | 0.97 | 0.907 | 5 |
| + graph check 6 cm + gyro 0.8° (I49) | **3** | 1.40 | 0.930 | **1** | 0.96 | 0.907 | 5 |

Most of the false accepts left after I46 were scans whose deskew silently lost the gyro (a request
just past the scan end, I48); the translation outliers are covered by the graph-odometry check
(I49). **All 4 remaining false accepts are GT glitches**: GT disagrees with both STRIDE and the
robot estimator, which agree (ROOT-1, TRIM-1 ×2, ARC-2; `fa_vs_bridge.py`), so 0 are attributable
to STRIDE. The price of the current Σ is conservatism: mean NEES
1–1.5 (ideal 6), i.e. the factors claim about 1.6–2.5× less precision than they have.
