# Benchmarks

STRIDE emits relative-pose factors, not a fused pose. To compare it with odometry systems
such as FAST-LIO2 and KISS-ICP, its factors are chained into a trajectory (or fused by the
reference GTSAM backend where stated) and scored with the same tools and ground truth as
the other methods. Every number below is from one x86 laptop, 2 threads per method, one job
at a time unless noted. Scoring code: `src/stride_tools/scripts/trajmath.py` (unit-tested), driven
by `benchmark.py` and `evaluate.py`.

What STRIDE reports that the others do not: a calibrated 6×6 covariance per factor, checked
by NEES against ground truth, and **false accepts** (factors whose error is outside
their own Σ, NEES > 40). The design goal is zero STRIDE-caused false accepts, at the price of
dropping some factors.

## GrandTour (ANYmal D, Livox Mid-360, 31 missions)

Real legged-robot data with 6-DoF ground truth from the
[GrandTour dataset](https://grand-tour.leggedrobotics.com) (ETH RSL). 31 missions have clean
ground truth (missions where independent references disagree were excluded before tuning).
Config: [`anymal_d_grandtour.yaml`](../src/stride_ros/config/anymal_d_grandtour.yaml). Bags are
converted with `grandtour_convert.py`.

Inputs to STRIDE: Mid-360 points, the Mid-360's internal gyro (deskew, seed, rejection only),
and the robot's own leg+IMU state estimate as a *translation seed and witness*. These inputs
can reject a match or widen Σ. They never enter the factor's value.

| | STRIDE (current defaults) | FAST-LIO2 (published Mid-360 config) |
|---|---|---|
| ATE per mission, geometric mean ratio STRIDE / FAST-LIO2 | 1.06× | 1.00× |
| Missions where STRIDE has the lower ATE | 13 of 27 | 14 of 27 |
| Missions diverged (ATE > 10 m) | 0 | 4 |
| Median translation error over 0.1 s | 5.8 mm | 11.3 mm |
| STRIDE-caused false accepts | 0 | – |
| Mean NEES (median over missions, 6-DoF; 6 = perfectly calibrated) | 1.21 (conservative; 0.63 before the I73 recalibration) | – |

The ratio and the win count use the 27 missions where FAST-LIO2 does not diverge.

Known losses: on KAEB-1, KAEB-3, HEAP-1 and SBB-1/2, FAST-LIO2 is clearly better. The causes
are a small along-track scale bias in long featureless stretches (KAEB) and a slide on a
degenerate platform (SBB-1). In both cases Σ was honest about the doubt, so these produced
no false accepts.

## Hilti SLAM Challenge 2022 (handheld Hesai XT32, 2 sequences)

A spinning 32-ring LiDAR carried by hand: fast turns (median 16–20°/s, p95 66–87°/s) in a
basement (Exp14) and a corridor with a gallery (Exp18), with 6-DoF ground truth. STRIDE runs with
the `hesai_xt32` preset. Its rotation Σ terms were chosen on Exp14 and checked on Exp18, which was
held out. Scripts, configs and fairness notes: [benchmarks/hilti2022](../benchmarks/hilti2022/).
Measured 2026-12-10 on an i5-13450HX laptop.

Front end (relative error over 0.1 s and 1 s where the method has its own estimate; `benchmark.py`
tier A):

| | STRIDE | FAST-LIO2 | KISS-ICP |
|---|---|---|---|
| Exp14: translation over 0.1 s / 1 s [mm] | **7.6** / **27.1** | 9.2 / 50.8 | 167 / 808 |
| Exp14: rotation over 0.1 s / 1 s [°] | 0.45 / **0.66** | **0.41** / 1.15 | 4.0 / 17.2 |
| Exp18: translation over 0.1 s / 1 s [mm] | **10.8** / **40.8** | 15.5 / 71.4 | 1188 / 6214 |
| Exp18: rotation over 0.1 s / 1 s [°] | **0.44** / **1.10** | 0.54 / 1.54 | 7.1 / 48.9 |
| Coverage (share of time with an own estimate) | 0.93 / 0.91 | 0.98 / 0.99 | 1.00 / 1.00 |

Whole trajectory (tier C ATE, rigid alignment): FAST-LIO2 0.14 m / 0.22 m; STRIDE 0.28 m on Exp14
and 6.6 m on Exp18; KISS-ICP 2.5 m / 5.6 m.

STRIDE's Exp18 trajectory number reflects 3 LOSTs. After each one, a new factor chain starts, and
a raw chained trajectory cannot connect the chains. In a graph with any other odometry source,
the gaps are bridged, which is how STRIDE is meant to be used. FAST-LIO2 integrates the IMU
through such moments.

Covariance and integrity (STRIDE only):

| | Exp14 (tuning) | Exp18 (hold-out) |
|---|---|---|
| Factors scored | 626 | 698 |
| False accepts, GT-anchored rotation | 0 | 1 |
| Mean NEES, GT-anchored rotation (6 = calibrated) | 0.93 | 1.05 |
| False accepts, plain 10 Hz GT interpolation | 1 | 3 |
| Availability | 0.94 | 0.89 |
| Processing time median / p99 [ms] | 3.8 / 8.4 | 4.6 / 16.6 |

With the Mid-360 rotation defaults, the anchored false accepts were 0 on Exp14 and 10 on Exp18
(DECISIONS I67).

The remaining Exp18 false accept is a real 1.1° roll error, confirmed by the gyro, at a moderate
29°/s. It is listed rather than tuned away on the held-out sequence. The plain scores use
interpolated 10 Hz ground truth, which during fast turns is off by more than a factor's own error.
See the [benchmark README](../benchmarks/hilti2022/README.md#scoring-strides-covariance-here).

## RTK-SLAM (handheld Mid-360, surveyed checkpoints)

The University of Stuttgart [RTK-SLAM dataset](https://rtk-slam-dataset.github.io/) (CC BY 4.0).
Ground truth is 87 surveyed checkpoints, so the metric is the dataset's own SE3 checkpoint RMSE
(one rigid alignment). The baselines are the dataset's published trajectories. FAST-LIO-SAM and
OKVIS2-X are full SLAM / visual-inertial systems with loop closure. STRIDE is drift-only LiDAR
odometry. Config: [`rtk_slam_handheld.yaml`](../src/stride_ros/config/rtk_slam_handheld.yaml),
scorer `rtk_slam_eval.py`.

| sequence | FAST-LIO-SAM | OKVIS-LVIG | OKVIS-VIG | STRIDE |
|---|---|---|---|---|
| Construction 1 (0.48 km) | 0.220 | 0.227 | 0.579 | 0.242 |
| Construction 2 (0.39 km) | 0.089 | 0.081 | 0.511 | **0.065** |
| Stadtgarten 1 (1.04 km) | 0.065 | 0.060 | 0.185 | 2.997 |
| Stadtgarten 2 (0.46 km) | 0.077 | 0.080 | 0.831 | 5.367 |

SE3 checkpoint RMSE [m], measured with an earlier STRIDE version (2026-12-03).

**Known limitation (park sequences):** the clock-health check reads the scan end from the last
*valid* point. When the handheld unit tilts toward open sky, the last returns of a Mid-360
scan are missing. The apparent scan end then moves by about 18 ms, so the check rejects scans
for seconds at a time. The debug trajectory carries a seed prediction through these gaps,
and a wrong carry-over offsets everything after it. In a fused system the backend bridges
the gaps with its own sensors. Between the gaps, most checkpoint-to-checkpoint legs are
accurate to a few cm.

## Simulation (ANYmal C, emulated Mid-360, 25 runs)

Gazebo runs of a trotting ANYmal C (outdoor yard, rough terrain), with 1 kHz ground truth.
STRIDE's RPE over 10 m is 0.14 % (FAST-LIO 0.26 % on the same segments), with 0 false accepts.
These bags are not public. The synthetic suite in `stride_synth` (13 scenarios including 11 fault
cases) runs in CI and gives 0 false accepts.

## Timing

On an x86 laptop with 2 threads, the median is about 10 ms and p99 about 20–55 ms per scan,
depending on map size. Jetson Orin timing on real Mid-360 data is not yet measured. The `jetson_orin` compute
preset (30 s map instead of the 1 km persistent map) cuts peak memory from 597 to 256 MB at
5–9 % more drift, but not measurably the time; see
[limitations.md](limitations.md#compute-budget-and-jetson-orin).
