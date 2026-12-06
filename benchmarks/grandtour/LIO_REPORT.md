# Why STRIDE trailed FAST-LIO2 on GrandTour, and what an IMU+LiDAR GTSAM backend changes

Session of 2026-12-06, branch `feat/lio-backend-grandtour`. Every number is reproducible with the
recipes at the end. Raw outputs are under `data/grandtour/lio/` (gitignored):
- `DIAGNOSIS.md`, `diag/`: the diagnosis;
- `sweep/`: backend parameter sweeps;
- `SUMMARY_*.md`: per-variant summaries.

Medians are over the 31 clean-GT missions unless a different count is stated. The 8 missions with
degraded GT stay excluded, as in I44.

## 1. Summary
- **The old comparison was stale.** It scored STRIDE from the 12-04 default config, before
  I45–I49. With the current `anymal_d_grandtour.yaml`, STRIDE has the **best short-term accuracy**
  of all methods:

  | metric | STRIDE | FAST-LIO2 |
  |---|---|---|
  | 0.1 s translation [mm] | 10.7 | 11.3 |
  | 0.1 s rotation [°] | 0.143 | 0.249 |
  | 1 s translation [mm] | 16.9 | 52.6 |
  | relative error over 60 s, intervals both cover [mm] | 400 | 675 |
  | divergences | 0 | 4 |

- **STRIDE loses only on drift over minutes and on how gaps are scored:**

  | metric [m] | STRIDE | FAST-LIO2 |
  |---|---|---|
  | tier-B ATE | 0.441 | 0.235 |
  | raw ATE | 0.310 | 0.232 |
  | raw ATE, STRIDE debug odometry | 0.237 | – |

  The causes, ranked by evidence:
  1. **Most of the tier-B gap (about 90 % of the median difference) comes from how the benchmark scores gaps, not from STRIDE.** A
     STRIDE factor spans the scans it rejected. The benchmark's 0.2 s `max_gap` throws that factor
     away and fills the span with the robot estimator, which scores 0.88 m ATE on its own. Scored
     with its own factors across those spans, STRIDE's tier-B ATE is 0.262 m against FAST-LIO2's
     0.243 m. The factor chains cover 0.992 of the time, against a 0.1 s coverage of 0.910.
  2. **Heading error turns into position error.** Replacing STRIDE's yaw with GT's lowers its
     oracle-gap ATE from 0.404 to 0.299 m. Replacing the full rotation lowers it to 0.196 m, below
     FAST-LIO2's 0.236 m. STRIDE's heading error is no larger than FAST-LIO2's (yaw drift 0.66 vs
     0.68 °/100 m). The difference is that FAST-LIO2's 1000 m persistent map anchors its position,
     while STRIDE's map forgets places after 30 s.
  3. **Tilt matters little.** It shows up in 6 missions only; median tilt drift is 0.51° for STRIDE
     and 0.49° for FAST-LIO2. FAST-LIO2's gravity state gives it no measurable tilt advantage here.
  4. **Short-term heavy tail.** STRIDE's median error is lower in every condition bin, but its p95
     is higher on flat ground, at speeds above 0.8 m/s and in turns of 5–15 °/s (27–28 mm against
     21–24 mm). These errors are white and do not accumulate (lag-1 correlation −0.42), so they
     barely affect ATE.
  5. **A situation specific to GrandTour: SBB-1, a busy railway station.** It has 6 LOSTs and
     10 s errors of up to 5.6 m between t = 160 and 210 s. Large moving objects are the likely
     cause, and a longer map memory makes it much worse (§3).
- **The new GTSAM backend, `src/lo_lio_example`, fuses the Livox IMU (preintegration) with
  STRIDE's factors.** It removes the coverage problem: coverage 0.993, 0 divergences, tier-B ATE
  21 % lower than STRIDE's factor chain (geometric mean, better on 21 of 31 missions). Results:

  | variant | tier-B ATE [m] | raw ATE [m] |
  |---|---|---|
  | Livox IMU only | 0.302 | 0.296 |
  | + leg odometry | 0.271 | 0.230 (FAST-LIO2: 0.232) |

  **The goal is not met in a paired comparison.** On the 27 missions where FAST-LIO2 does not
  diverge, it still has the lower ATE on 20 to 22 of them. The reasons:
  - What is left is long-term heading drift, and an IMU without a magnetometer cannot observe yaw.
  - The Mid-360 accelerometer on ANYmal is poor: 0.15–0.45 m/s² low-frequency error while walking,
    and it clips at ±4 g. It has to be weighted weakly.
- **No front-end change was adopted.** Longer map memory is the one lever that reaches FAST-LIO2
  on long-term drift (TTL 300 s: raw ATE 0.223 m). It fails the safety gate: SBB-1 diverges, and
  STRIDE-attributable false accepts appear (§3).

## 2. Diagnosis method (`benchmarks/grandtour/diagnose.py`)
Per mission and method:
- **Gap attribution.** Tier B with gaps filled by the robot estimator (B), by STRIDE's own factors
  inside a segment (S), and by GT motion (O, oracle).
- **Attitude attribution.** The oracle trajectory re-integrated with GT roll/pitch, GT yaw or the
  full GT rotation substituted. Also: vertical against horizontal error, and error against distance.
- **Error by condition at 0.1 s and 1 s.** Binned by terrain (the triage rule), speed and angular
  rate, on intervals both methods cover.
- **Revisits.** Share of time spent within R of a place last seen more than 30 s earlier, and its
  Spearman correlation with the ATE difference. No correlation was found at R = 3, 10 or 20 m.
- **Per-mission dominant cause.** Its tier-B ATE matches `bench.json` exactly. Full tables:
  `data/grandtour/lio/DIAGNOSIS.md`.

## 3. Approaches, critiques, decision
| # | approach | critique | measured | decision |
|---|---|---|---|---|
| A | **GTSAM backend: Livox IMU preintegration (CombinedImuFactor) + STRIDE BetweenFactors, fixed-lag iSAM2** (the user's request, and the architecture STRIDE is designed for) | Consumer IMU with foot-impact vibration. Yaw is unobservable. STRIDE's Σ is conservative. The gyro is used both in STRIDE and here (deskew, seed and reject only, never in the factor cost, so no double counting). | Tier-B ATE 0.441 → 0.302 m; 21/31 missions better; coverage 0.993; 0 divergences; 0.2–0.3 ms per update | **Built.** Headline `--acc-noise 3 --cov-scale 0.25` |
| A′ | A + robot estimator (leg odometry) as weak between-factors | Unfair against FAST-LIO2, which has no leg input; the bridge's own drift enters | Raw ATE 0.230 m, tier-B 0.271 m; FAST-LIO2 still better on 20/27 paired missions | Ablation (`--acc-noise 10 --legs 0.2/0.05`) |
| B | Longer map memory (`map.ttl`, `map.radius`) | Stale or moving objects; old map content that has drifted gets re-registered | TTL 300: raw 0.310 → 0.223 m, but SBB-1 diverges (2.5 → 66 m), +5 false accepts, 0.1 s 10.7 → 11.4 mm. TTL 90: 0.242 m, +1 STRIDE-attributable false accept (LEICA-1, 48 mm). Backend on TTL 90: 0.351 m, 1 divergence | **Rejected** (gate: 0 STRIDE-attributable false accepts) |
| C | Gravity or tilt prior inside lo_core | Breaks hard rule 1; tilt is not the dominant error anyway (§1, cause 3) | – | Rejected |
| D | More coverage (fewer rejects, I47) | Rule 2 says a missing factor is fine. The backend already bridges gaps, and the coverage loss is mostly a scoring effect (§1, cause 1) | – | Not needed with A |
| E | Registration tuning for the 0.1 s tail | The 0.1 s error is white and does not drive ATE; risk of overfitting to GrandTour | STRIDE already leads at 0.1 s | Not pursued |
| F | Loop closure / global map | Out of scope for odometry; FAST-LIO2 has none either | – | Rejected; see §5 |

Backend sweep: 25 tuning missions, 21 points (`lio_sweep.py`).
- **Accelerometer noise.** Values of 1 to 10 are all better than FAST-LIO-like 0.3. The optimum is
  around 3.
- **Gyro noise.** Tighter is worse.
- **STRIDE Σ × 0.25 is best.** This matches its mean NEES of about 1.3, against an ideal 6.
- **No effect:** lag 3 vs 10 s; Huber kernel; a larger accelerometer bias random walk.

Held out (6 missions): backend raw ATE 0.105 m against STRIDE's 0.151 m. FAST-LIO2 diverges on 3
of the 6.

## 4. Final numbers (31 clean-GT missions, medians; `data/grandtour/bench_v2/SUMMARY.md`)
| method | A cov 0.1 s | A 0.1 s mm | A 0.1 s ° | A 1 s mm | B ATE m | C ATE m | C rot ° | C RPE100 % | diverged |
|---|---|---|---|---|---|---|---|---|---|
| STRIDE factors (current config) | 0.912 | 10.7 | 0.143 | 16.9 | 0.441 | 0.310 | 1.21 | 0.74 | 0 |
| STRIDE debug odometry | 0.957 | 10.7 | 0.162 | 16.6 | 0.298 | 0.237 | 1.20 | 0.68 | 0 |
| **STRIDE + LIO backend (Livox IMU)** | 0.992 | 15.2 | 0.143 | 23.5 | 0.302 | 0.296 | 1.11 | 0.75 | 0 |
| same, smoothed (3 s lag) | 0.992 | 10.7 | 0.139 | 21.8 | 0.299 | 0.296 | 1.11 | 0.75 | 0 |
| STRIDE + LIO backend + legs | 0.992 | 10.9 | 0.137 | 24.0 | 0.271 | 0.230 | 1.13 | 0.68 | 0 |
| FAST-LIO2 | 0.991 | 11.3 | 0.249 | 52.6 | 0.235 | 0.232 | 1.73 | 0.94 | 4 |
| KISS-ICP (20 m) | 0.997 | 18.7 | 0.614 | 36.9 | 0.343 | 0.344 | 1.68 | 0.94 | 0 |
| STRIDE, map TTL 90 s (not adopted) | 0.910 | 11.0 | 0.145 | 18.1 | 0.416 | 0.242 | 1.20 | 0.73 | 0 |

STRIDE factor metrics with the current config (40 GT missions):
- 4 false accepts on the 31 clean missions, all GT glitches (ARC-2, ROOT-1, TRIM-1 ×2, checked with
  `fa_vs_bridge.py`);
- mean NEES 1.23, availability 0.926.

The backend changes nothing in STRIDE itself.

## 5. Recommendation (needs the owner's decision)
1. **Use the backend pattern for integration.** Consumers should fuse STRIDE factors with their own
   IMU as `lo_lio_example` does, including Σ × 0.25 or an equivalent κ change, because STRIDE's Σ
   is conservative by design. On a robot with a better IMU, such as ANYmal's own, the accelerometer
   can be trusted more. That IMU is not in the converted bags (it needs a Kleinkram download).
2. **Close the remaining long-term gap with persistent maps that are safe against drift and moving
   objects.** Examples: submaps with a re-anchoring check, where revisits register against old
   submaps only through an integrity-checked, Σ-inflated factor. FAST-LIO2's advantage comes from
   its persistent map, and its 4 divergences show the cost of doing that without checks. This is a
   lo_core design change.
3. **Optionally, score gaps fairly in `trajmath` with an S-tier.** It would change earlier
   benchmark numbers, so it was left untouched; `diagnose.py` reports S instead.

## 6. Reproduce
```bash
benchmarks/grandtour/run_stride_v2.sh 5                    # STRIDE, current config, bags kept
ros2 run lo_tools benchmark.py data/grandtour/bench_v2
python3 benchmarks/grandtour/diagnose.py data/grandtour/bench_v2
python3 benchmarks/grandtour/lio_sweep.py tuning "lio=--acc-noise 3 --cov-scale 0.25"   # or heldout / clean
METHOD=stride_lio benchmarks/grandtour/run_lio.sh <mission> --acc-noise 3 --cov-scale 0.25
METHOD=stride_lio_legs benchmarks/grandtour/run_lio.sh <mission> --acc-noise 10 --legs --leg-sigma-trans 0.2 --leg-sigma-rot 0.05
benchmarks/grandtour/run_stride_variant.sh ttl90 - 4 "map.ttl=90"   # front-end variants
python3 benchmarks/grandtour/bench_summary_v2.py data/grandtour/bench_v2
python3 benchmarks/grandtour/paired.py data/grandtour/bench_v2 stride_lio fastlio2 --key ate_rmse_m
```
Live progress page used during the session: `python3 benchmarks/grandtour/lio_dashboard.py`
(`http://localhost:8765`).
