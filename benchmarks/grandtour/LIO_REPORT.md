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

## 7. Long map, 300 s, safety-checked (opt-in; session of 2026-12-07, branch `feat/long-map-300s`)
Recommendation 2 of §5, built as `long_map.enable` (default **off**). Design and checks:
`docs/design/long_map.md`, DECISIONS I53. §1–§6 above are unchanged; this section adds new runs only.

**Result: the acceptance gate fails.** The safe configuration does not deliver the 300 s drift gain.
Every configuration that pulled harder broke a safety or robustness item on the tuning set.

### 7.1 Gate (31 clean-GT missions, long map 300 s with the committed `long_map.*` defaults)
| item | required | result | |
|---|---|---|---|
| STRIDE-caused false accepts | 0 | **1** (KAEB-1, 173.2 s, 0.84°, NEES 46) | fail |
| lost track (C or B ATE > 10 m), SBB-1 keeps track | 0 | 0; SBB-1 0.415 m (baseline 2.49 m) | pass |
| median raw (C) ATE | < 0.310 m, target ≤ 0.232 | **0.312 m** | fail |
| 0.1 s translation error | ≤ 11.4 mm | 10.4 mm (baseline 10.7) | pass |
| zero allocations / deterministic / flag-off identical | yes | yes (tests; 7 bags identical vs 3b03b9b; 1 and 4 workers bit-identical) | pass |

The brief also asks for horizons 90 and 180 s when the gate fails. Both fail it too (§7.2).

### 7.2 Numbers (31 missions, medians; `data/grandtour/lio/cmp_lm31/SUMMARY.md`)
| method | A 0.1 s [mm] | A 1 s [mm] | B ATE [m] | C ATE [m] | C coverage | diverged | STRIDE FA | losts | C wins vs FAST-LIO2 |
|---|---|---|---|---|---|---|---|---|---|
| STRIDE 30 s (baseline, this build) | 10.7 | 16.9 | 0.441 | 0.310 | 0.930 | 0 | 0 | 20 | 11/31 |
| plain `map.ttl` 300 (I52, reproduced bit-identically) | 11.4 | 18.3 | 0.411 | **0.223** | 0.930 | 1 (SBB-1 66 m) | 5 | 29 | 14/31 |
| long map 300 s | **10.4** | 16.9 | **0.368** | 0.312 | 0.932 | 0 | 1 | 16 | 11/31 |
| long map 180 s | 10.3 | 16.8 | 0.368 | 0.320 | 0.932 | 0 | 2 | 17 | 11/31 |
| long map 90 s | 10.7 | 16.7 | 0.390 | 0.312 | 0.931 | 0 | 2 | 32 | 11/31 |
| + IMU backend: baseline / ttl 300 / long map 300 | 15.2 / 15.6 / 14.9 | 23.5 / 24.2 / 24.1 | 0.302 / 0.319 / 0.313 | 0.296 / 0.274 / 0.354 | 0.993 | 0 / 1 / 0 | | | 9 / 10 / 9 |
| + IMU + legs: baseline / ttl 300 / long map 300 | 10.9 / 11.6 / 10.7 | 24.0 / 24.1 / 23.9 | 0.271 / 0.231 / 0.269 | 0.230 / 0.220 / 0.230 | 0.993 | 0 | | | 11 / 11 / 11 |
| FAST-LIO2 | 11.3 | 52.6 | 0.235 | 0.232 | 0.991 | 4 | | | |

FA = factor NEES > 40 against GT, attributed as in `fa_vs_bridge.py`. "Unclear" counts as STRIDE;
there were none. All runs share the same 4 GT glitches (ARC-2, ROOT-1, TRIM-1 ×2). Losts =
state-machine LOST count; the long map lowers it from 20 to 16, all on SBB-1 (6 → 2).

Named missions (C ATE / B ATE [m] / A 0.1 s [mm]):

| mission | baseline | ttl 300 | long map 300 | FAST-LIO2 |
|---|---|---|---|---|
| SBB-1 | 2.492 / 2.065 / 25.8 | 66.240 / 14.788 / 44.3 | **0.415 / 0.446 / 20.0** | 0.250 / 0.251 / 9.8 |
| LEICA-1 | 0.054 / 0.141 / 7.0 | 0.043 / 0.115 / 6.9 | 0.054 / 0.113 / 7.3 (FA-free; NEES 39.9 at 264.7 s) | 0.050 / 0.050 / 8.2 |
| KAEB-1 | 0.362 / 0.645 / 22.2 | 0.365 / 0.696 / 22.6 | 0.396 / 0.757 / 21.7 (1 FA) | 0.129 / 0.130 / 13.9 |

Raw ATE changes by more than 5 % on only 5 of 31 missions: better on SBB-1, PIL-1, ETH-3 and
SPX-2, worse on KAEB-1. Through the IMU backend the long map is worse
(0.296 → 0.354 m).

### 7.3 Checks, flushes, cost
- **Long-map status over all 129 154 scans (300 s):**

  | status | scans | share |
  |---|---|---|
  | used | 57 548 | 44.6 % |
  | no overlap | 51 592 | 39.9 % |
  | suspended (scene change) | 8 333 | 6.5 % |
  | not eligible (DEGRADED or a fallback flag) | 8 244 | 6.4 % |
  | per-submap residual (blacklist) | 1 688 | 1.3 % |
  | empty | 1 390 | 1.1 % |
  | not converged | 210 | 0.2 % |
  | cooldown | 100 | 0.1 % |
  | motion prior | 49 | 0.04 % |
  | χ² | 0 | 0 |
  | low inliers | 0 | 0 |

- **Watchdog flushes:** 1 (KAEB-1); 52 chain resets flushed the map.
- **Timing:** one worker, 2 threads pinned to cores 2–3 as on the Orin, x86 laptop, 4 missions
  (SBB-1, PIL-1, ARC-1, LEICA-1; 22 435 scans):

  | | p50 | p99 | long-map stage p50 / p99 |
  |---|---|---|---|
  | baseline | 8.2 ms | 20.8 ms | – |
  | long map | 11.1 ms | 26.0 ms | 2.1 / 10.6 ms |

- **Orin estimate:** × 1.75, the largest Orin/x86 ratio measured on the same `lo_replay` bags in
  `origin/feat/orin-bringup` PLAN (room 7.5/4.3 and crowd 7.3/4.4 ms at the median, 11.4/7.2 and
  14.2/8.2 at p99). Baseline ≈ 14 / 36 ms, long map ≈ 19 / 46 ms, against the 25 / 50 ms budget.
  The p99 margin shrinks to about 4 ms. This is an estimate, not a measurement.
- **Peak RSS:** 226 → 303 MB (+77 MB, of which the long-map pool is about 76 MB).

### 7.4 Tuning (10 missions: SBB-1, SBB-2, ETH-1, ETH-3, ARC-1, KAEB-1, SPX-1, PIL-1, SNOW-1, GRI-1)
LEICA-1 and the 6 held-out missions were not used. Log: `data/grandtour/lio/long_map_tuning.md`.

| run | change | STRIDE FA | C ATE | A 0.1 s | outcome |
|---|---|---|---|---|---|
| baseline | – | 0 | 0.149 | 12.1 | |
| t1 | first defaults (gain 0.25, clamp 5 mm/0.05°) | 0 | 0.145 | 13.0 | ETH-1 0.155 → 0.529 (2 new LOSTs) |
| t2a | `drift_weight` 0 | 0 | 0.150 | 12.6 | SBB-1 lost track (58 m): 57 REJECT, chain break |
| t2b | `drift_weight` 0, gain 0.05, clamp 2 mm/0.02° | 4 | 0.147 | 12.0 | KAEB-1 ×3, SPX-1 |
| **t2c** | `drift_weight` 1, gain 0.05, clamp 2 mm/0.02° | 0 | 0.147 | 12.2 | adopted |
| t3 | `drift_weight` 0.1, + t2c | 3 | 0.148 | 12.0 | SBB-1 lost track (83 m), 23 LOSTs |

Two findings:
- **The pull is mostly noise.** The per-scan disagreement between the tiers is about 5 mm / 0.04°
  (p50), while real drift is about 0.1 mm per scan, so a large gain feeds noise into the pose.
- **Per-voxel drift variance hides the drift.** Treating D1 as independent per-voxel variance
  makes old voxels nearly weightless. Lowering it (`drift_weight`) gives the long map real pull,
  but on this set that pull broke SBB-1 and KAEB-1.

### 7.5 Which check let the mistakes through, and a proposed fix
Every STRIDE-caused false accept fits one pattern:
- **The runs:** KAEB-1 173.2 s at 300 s and 180 s; LEICA-1 264.7 s at 90 s; LEICA-2 396.4 s at
  90 s and 180 s.
- **Where they land:** the first tight factor after a seed-fallback stretch ends (flags
  SEED_FALLBACK|SEED_NO_GRAPH → none), where STRIDE's own Σ halves. The baseline is already
  marginal at these factors (NEES 5–6).
- **No long-map correction caused the error directly.** No correction falls inside the factor
  span, except 0.1 mm at LEICA-1 against a 43 mm error. The cause is the recent map: earlier
  corrections were inserted through S8, so the same registration lands further off.
- **No long-map check can see this.** E5 inflates Σ only for corrections inside the span, and
  E3/E4/G2/G3 judge only the long result. So no check fired. χ² never fired at all, because with
  `drift_weight` 1 and the full drift model in Σ it is effectively loose. That is a second open
  point.

**Proposed fix: decouple the correction from the recent map.**
- Keep the recent map and STRIDE's registration chain on the uncorrected T_r, bit-identical to
  flag off.
- Emit poses C·T_r, where C is the slowly updated, clamped and checked long-map correction. The
  long registration queries the recent tier through C⁻¹.
- Each factor then differs from today's only by C_i⁻¹C_j, which is bounded by the clamp and
  covered by E5.
- Today's failure path (corrections → recent map → later registrations) disappears, and stronger
  pull (a lower `drift_weight`, needed for the drift gain) can be tested again.
- The cost: STRIDE's internal drift stays as today, and only the emitted chain is corrected.

Not implemented in this session.

### 7.6 Open risks
- The 300 s gain of plain `map.ttl` (0.223 m) is not reached by any safe configuration tested.
  It comes from strong old-map pull, which is exactly what produced the false accepts and the
  lost tracks.
- The false accepts sit at marginal STRIDE spots, so they are sensitive to small changes: t2c had
  none on KAEB-1, and lm300, with only the watchdog tightened, has one.
- The χ² gate is inactive at the defaults.
- Carving leaves about 28 % of ghost voxels at grazing angles (synthetic test).
- The Orin p99 margin is about 4 ms (estimated).

### 7.7 Reproduce
```bash
benchmarks/grandtour/run_stride_variant.sh lmbase - 4 "" $(cat missions31)
benchmarks/grandtour/run_stride_variant.sh lm300 - 4 "long_map.enable=true" $(cat missions31)   # lm90/lm180: + long_map.horizon=90/180
STRIDE_RUN=stride_lm300 METHOD=stride_lm300_lio benchmarks/grandtour/run_lio.sh <m> --acc-noise 3 --cov-scale 0.25   # + _legs as in §6
python3 benchmarks/grandtour/long_map_report.py cmp data/grandtour/lio/cmp_lm31 stride_lmbase stride_ttl300 stride_lm300 stride_lio
ros2 run lo_tools benchmark.py data/grandtour/lio/cmp_lm31
python3 benchmarks/grandtour/long_map_report.py fa lmbase lm300      # false accepts by cause
python3 benchmarks/grandtour/long_map_report.py checks lm300         # check counts, timing, RSS
scripts/check_flag_off.sh run new install && scripts/check_flag_off.sh compare base new   # flag-off identity
```
`missions31` = `long_map_report.py`'s `clean_missions()` (three_hat.json GT < 5 mm, without ICE-1).

## 8. Persistent 1 km map + moving-object re-solve (opt-in; session of 2026-12-08, branch `feat/persistent-map`)
New keys, added default **off** (flag-off output bit-identical, SBB-1 hash `29ce934eb52b1305`) and
switched **on** by default afterwards (DECISIONS I60; flag-on GrandTour output = run `pm8`):
`seed.graph_gate_observable` (I54), `witness.*` + I55 floors (`cov.graph_check_min` 0.04,
`cov.graph_check_rot_min_deg` 0.4), `map.persistent` (I56), `witness.resolve` (I57). §1–§7 are
unchanged.

**Result: the acceptance gate passes.** On the owner's request the configuration is now the default (I60).

### 8.1 Gate (31 clean-GT missions, run `pm8`: hybrid persistent map + I54 + I55 + I57)
| item | required | result | |
|---|---|---|---|
| STRIDE-caused false accepts | 0 | 0 (the 4 shared GT glitches only) | pass |
| lost track (C or B ATE > 10 m) | 0 | 0; SBB-1 0.644 m (baseline 2.49) | pass |
| median raw (C) ATE | < 0.310 m, aim ≤ 0.232 | **0.131 m** | pass |
| 0.1 s translation error | ≤ 11.4 mm | 10.6 mm | pass |
| zero allocations / deterministic / flag-off identical | yes | yes (109/109 tests incl. `NoAllocationPerScan`, SBB-1 hash) | pass |

The median is a jumpy statistic here. The sorted per-mission values have a gap between 0.150 and
0.223 m, so one mission (PIL-1 0.599 → 0.131 m) moves it by 0.07 m. The paired view is fairer.
Per mission, pm8 raw ATE is 1.09× FAST-LIO2's (geometric mean over the missions where both stay
< 10 m), better on 15/31. Today's build is 1.36× (11/31). FAST-LIO2 diverges on 4 missions,
STRIDE on none.

### 8.2 Numbers (medians; `data/grandtour/lio/cmp_pm8/SUMMARY.md`)
| run | A 0.1 s [mm] | B ATE [m] | C ATE [m] | vs FAST-LIO2 per mission | STRIDE FA | lost tracks | LOSTs |
|---|---|---|---|---|---|---|---|
| today (30 s map) | 10.7 | 0.441 | 0.310 | 1.36×, 11/31 | 0 | 0 | 20 |
| plain 1 km map, no checks (Stage 0) | 11.4 | | 0.149 | 1.07×, 15/31 | 7 | 1 (SBB-1) | 27 |
| 1 km, confirmed static only (5 scans / 3 s) + guard (pm6) | 10.9 | | 0.261 | 1.19×, 13/31 | 0 | 0 | 22 |
| hybrid: keep all + carving + cube + guard (pm7) | 11.2 | 0.377 | 0.154 | 1.12×, 14/31 | 0 | 0 | 22 |
| **pm7 + moving-object re-solve (pm8)** | **10.6** | 0.362 | **0.131** | **1.09×, 15/31** | 0 | 0 | 32 |
| FAST-LIO2 | 11.3 | 0.235 | 0.232 | | | 4 diverged | |

Named missions, raw ATE [m] (today / pm7 / pm8 / FAST-LIO2): SBB-1 2.492 / 0.663 / 0.644 / 0.250,
PIL-1 0.599 / 0.154 / 0.131 / 0.156, KAEB-1 0.362 / 0.387 / 0.378 / 0.129, HIL-1 0.452 / 0.385 /
0.376 / 0.310, LEICA-1 0.054 / 0.043 / 0.043 / 0.050.

### 8.3 Cost and open risks
- **LOSTs 20 → 32**, almost all on SBB-1 (6 → 14) and HIL-1 (0 → 3). Track is kept (chains
  restart, no false accept), but availability drops slightly (A coverage 0.912 → 0.908). Not yet
  explained.
- **Timing (laptop, one replay alone):** total p99 PIL-1 33 ms, KAEB-1 55 ms. Extra solves (guard
  + re-solve) p99 16 / 28 ms. The worst scans are re-bins of a large map (70–140 ms; 264 ms max in
  the 3-parallel suite). Est. Orin ×1.75: KAEB-1 p99 ≈ 95 ms, above the 50 ms spec. Two cuts
  were tried and dropped: a 30 s re-bin hysteresis left the map at the wrong scale (PIL-1
  0 → 9 LOSTs), and a 2-iteration guard did not converge on 90 % of guarded scans.
- **Memory:** peak RSS 597 MB (SPX-1) vs 226 MB today (capacities 1.5 M fine / 300 k coarse).
- **B ATE** (gaps bridged by the robot estimator) stays 0.36 m vs FAST-LIO2 0.235. The remaining
  gap is availability (rejected scans), not drift.
- **Moving objects on real data** are a hypothesis. 2 % of scans were re-solved, but there is no
  per-scan GT of what moved. The train cases are verified in simulation only (departing train
  2 → 0 false accepts, walking train 216 → 0; lying witnesses never accepted).

### 8.4 Reproduce
```bash
# as run (before I60); since I60 these are the defaults, so any --set that leaves them unchanged gives the same output
benchmarks/grandtour/run_stride_variant.sh pm8 - 3 "map.persistent=true;seed.graph_gate_observable=true;cov.graph_check_min=0.04;cov.graph_check_rot_min_deg=0.4;witness.resolve=true;limits.map_fine_capacity=1500000;limits.map_coarse_capacity=300000" $(cat data/grandtour/lio/missions31.txt)
python3 benchmarks/grandtour/long_map_report.py cmp data/grandtour/lio/cmp_pm8 stride_lmbase stride_pm7 stride_pm8
ros2 run lo_tools benchmark.py data/grandtour/lio/cmp_pm8
python3 benchmarks/grandtour/paired.py data/grandtour/lio/cmp_pm8 stride_pm8 fastlio2
```

## 9. Where STRIDE trails FAST-LIO2, and why (analysis, 2026-12-08; run `pm8` = current defaults)

Tier C (raw trajectory, rigid ATE) against FAST-LIO2 on the 31 clean-GT missions. Analysis code:
`benchmarks/grandtour/loss_dive.py`; outputs in `data/grandtour/lio/acc/`. Explainer artifact:
`data/accuracy_explainer/` (built by `build.py`).

### 9.1 Sorting the 31 missions

| kind | missions | note |
|---|---|---|
| STRIDE loses (> 10 %) | KAEB-1 2.9×, SBB-1 2.6×, KAEB-3 1.6×, ETH-1, HEAP-1, SNOW-3 1.25×, HIL-1 1.2× | the real losses (9.2) |
| tie (±10 %) | ALB-2, ALB-3, ARC-4, ARC-5, GRI-1, CYN-1 | 5 of 6 with error vectors correlated ≥ 0.93 between the methods: shared reference drift (ALB-3: both 0.908 m, vectors differ by 3 cm) |
| scoring artifact | LEICA-2 (chain stitched at identity: 10.6 m published, 0.571 m debug odometry = FAST-LIO2), ETH-3 (same, 0.083 vs 0.065), SBB-2 (FAST-LIO2 coverage 0.21) | |
| FAST-LIO2 diverged | ARC-2, ARC-3, SPX-1, SPX-2 | |
| STRIDE wins | 11 missions | |

Locally STRIDE is better almost everywhere: median 10 s drift lower on 30 of 31 missions; common-interval
error 10.6 vs 11.3 mm at 0.1 s, 16.7 vs 52.6 mm at 1 s. FAST-LIO2 wins only past about a minute.

### 9.2 Causes of the 7 real losses

- **A. Distance scale excess.** Length of 10 s displacements vs GT: median STRIDE +0.22 %, FAST-LIO2 +0.19 %
  (26 missions); STRIDE's excess is positive on 21 of 26 and largest where it loses (KAEB-1 +0.96 vs +0.19,
  KAEB-3 +0.68 vs +0.27, HIL-1 +0.43 vs +0.20). Dividing each step by (1 + excess) post hoc: KAEB-1
  0.372 → 0.233 (F 0.129), ETH-1 0.125 → 0.103 (F 0.100), HEAP-1 0.078 → 0.061 (F 0.058), SNOW-3 0.066 →
  0.045 (F 0.053), KAEB-3 0.373 → 0.315 (F 0.236). Not the cause (KAEB-1 replays, scale stays +0.89..+0.96 %):
  deskew off, LiDAR time offset ±10 ms, finer voxels (+0.99 %), no correspondence freeze (+0.99 %).
  **Lead: point-covariance flatness.** `knn.k` 20 → +1.38 % (ATE 0.522); `knn.plane_eps` 0.01 / 0.05 / 0.2 →
  +0.75 / +0.64 / +0.55 % (ATE 0.261 / 0.193 / 0.151; FAST-LIO2 0.129), availability 0.916 / 0.927 / 0.934 vs
  0.896, false accepts 0, mean NEES 1.17 / 0.79 / 0.69 vs 2.23. KAEB-1 only: needs the 31-mission gate.
- **B. Seed fallback in a degenerate corridor (SBB-1).** At 173.8 s the robot estimator (`/bridge/odom`)
  jumped ~1 m; the seed gate rejected it and STRIDE seeded translation from its own last velocity while the
  robot slowed to a stop on the platform (along-track degenerate). STRIDE moved 0.68 m backwards while GT moved
  0.43 m forward (174.0–175.5 s); the along-platform error flips +0.78 → −0.82 m, most of SBB-1's 0.64 m ATE.
  Σ was honest: σ 1.9–2.9 m along that axis on most factors, translation NEES ≤ 0.8. The seed itself is not
  the drift source at 1 s (correlation of along-track errors with the seed's 0.08).
- **C. Heading random walk on a few missions.** Per-factor yaw error zero-mean, 0.07–0.15° RMS, no yaw scale
  bias; it walks 2.4–3.8° per mission. Clear cost only on KAEB-1 (120 s: 0.64° vs 0.30°) and on slopes
  (HIL-1 53 s +1.68° vs −0.35° at 10.8° tilt; CYN-1 11–12°).
- **D. Structural.** A chain of relative factors keeps every step error; FAST-LIO2's (larger) step errors are
  pulled back by its map and IMU state and cancel. The gyro alone is not the reason: Livox gyro integration
  with the start-standstill bias drifts 1–140° over 30–240 s windows (`gyro_heading.json`), far worse than
  either method.

### 9.3 Next steps (ranked)

1. Gate `knn.plane_eps` (0.01 / 0.05 / 0.2) on the 31 missions: accuracy, false accepts, NEES, 0.1 s error.
2. In seed fallback along degenerate directions, decay the LO-velocity seed (seed only; Σ unchanged).
3. Report the fused result (`lo_lio_example` / GTSAM with legs) next to tier C.
4. Heading slips at 8–12° tilt (KAEB-1, HIL-1, CYN-1).

## 10. Fixes reviewed: per case, per environment, from other projects (2026-12-09; analysis only, nothing run)
Three research agents (per case, surroundings, other LiDAR projects) and three critics, one per report;
artifact https://claude.ai/artifact/5CJ25yXtAEvTELtq1trj9H (source `data/accuracy_fixes/`).

### 10.1 Corrections to §9
- **C (heading) is not a loss driver.** No discrete slips: heading is per-scan jitter plus slow drift. KAEB-1
  120 s yaw drift (frame-free medians): STRIDE 0.69°, FAST-LIO2 0.34°, KISS-ICP 0.99° (and KISS still scores
  0.144 m); after alignment STRIDE's yaw rms is lower than FAST-LIO2's on 6/7 losses. The losses are horizontal.
- **D is mostly a scoring effect.** STRIDE's median RPE is below FAST-LIO2's at 120 s on 22/22 scoreable
  missions, losses included; a small consistent along-track bias integrates into rigid ATE on long open paths.
  Turn rate (ρ −0.58 with the ATE ratio) predicts no RPE ratio at 10–200 s.
- **A is algorithmic, per scan, and resolution-dependent.** KAEB-1 10 s scale: STRIDE +1.03 %, FAST-LIO2
  +0.26 %, KISS-ICP +0.30 % at 1 m voxels, +0.59 % at 0.2 m voxels (no normals). Map memory 30 s–1 km changes it
  < 0.1 %. plane_eps 0.2 removes ~40 % of the surplus, so flat covariances are not the whole story.
- **B (SBB-1):** the estimator's pose stepped +1.2 m at 174 s and stayed offset while its twist stayed sane
  (0.25–0.46 m/s). The 376–384 s "revisit" event is the keep-all persistent map pulling the slide back
  (error (−1.22, −0.88) → (−0.15, −0.26) m, Σ inflated): evidence for I60, not a rule-2 problem.
- **Mount:** the Mid-360 is upside down on GrandTour's ANYmal (tf + accelerometer z = −9.77): 12–13 % of returns
  above the horizon, median range 1.5–2.7 m. The voxel rule (0.1·median range) tracks ground distance.
  GrandTour-specific tuning belongs in `anymal_d_grandtour.yaml`.
- **Tooling bugs found:** world-frame yaw/vertical analyses of fastlio2/kiss TUMs are wrong (their world frame is
  the upside-down first sensor frame); scans.csv `inserted`, `raw_t`, `applied_t` are 0 on every scan; the fault
  suite ignores bag `--set` overrides.

### 10.2 Fixes (verdict after critique)
| # | Fix | Verdict |
|---|---|---|
| F1 | global `knn.plane_eps` 0.05/0.2 (KAEB-1: ATE 0.372 → 0.151, 0.1 s 19.5 → 7.1 mm, FA 0) | keep with fix: screen counter-bias and structured missions; gate on per-direction NEES p95, 30 s yaw p99, fault suite |
| F2 | SBB-1 seed: jump = pose step disagreeing with twist (≥ 0.5 m/s); twist-seed during hold-off / seed-only re-base; decayed, σ-growing fallback in unseen axes | keep with fix; I55/I57 keep raw poses; judge on local error (oracle still 0.40 vs F 0.25) |
| F3 | probes for the remaining bias: `map.insert_dist`, fixed 0.3 m voxel, ε 1.0, `max_pts_voxel`; then a continuous voxel law | needs experiment |
| F4 | lower `degeneracy.lambda_min` (KISS tracked the platform) | needs experiment, fault cases decide |
| F5 | per-point ε from λ3/λ2 + λ2 floor | only if F1 hurts structured missions |
| F6 | tooling: frame-free yaw, local-window error, scan-log columns, fault-suite override | keep, do first |
| F7 | κ re-tune on per-direction NEES p95 | last |
| F8 | fused backend on the 7 losses | keep |
Dropped: tighter gyro yaw check, turn-rate trigger, elastic deskew, χ² gate, gyro-basin yaw re-solve, ground cap,
vegetation weights, LiDAR standstill, straight-run anchoring, GenZ hybrid as corridor fix.
Deferred to camera/legs (listed only): along-track on platforms (but legs were the worst source on SBB-1),
standstill, scale on rough ground (mixed), heading above +7°, semantics, rain, movers, sway/slip, loop closure.

### 10.3 Experiment queue (replaces §9.3)
Q0 tooling → S1 ε 0.2 on ROOT-1, SNOW-1, LEICA-1, ARC-2, SPX-3 → S2 insert_dist 0.3/0.5 → S3 fixed voxel 0.3 →
S4 attribution probes → S5 `seed.graph_holdoff=0.5` → S6 `degeneracy.lambda_min=0.01` + fault cases → code arms →
G1 31-mission gate (≤ 2 arms) → G2 κ + fused. Pass criteria in the artifact.

### 10.4 Results of the queue (2026-12-09): F2 + capped F5 on by default
Tools: `acc_screen.py` (scorer; `screens/<run>.json`), `acc_queue.py` (sequential runner, deletes bags),
`pm_dashboard.py --plan data/grandtour/lio/acc_plan.json` (port 8766, screen panels + queue),
`fa_attrib.json` (false accepts attributed to GT glitches on bit-identical reruns). Base `acc0` = pm8
defaults (bit-identical output hashes). "Debug ATE" = continuous debug odometry; tier-C ATE has a
chain-restart artifact after LOSTs (ARC-3, PIL-1, LEICA-2 jump to metres), so it was read alongside.

**Screens (8–10 missions each, one knob):**

| Screen | Knob | Result | Verdict |
|---|---|---|---|
| S1 | `knn.plane_eps` 0.2 (global) | KAEB-1 0.378 → 0.152; LEICA-1 0.043 → 0.667 (1 LOST), ARC-2 0.1 s +17 %, crowd fault scene 2 FA | rejected as global |
| S2 | `map.insert_dist` 0.3 / 0.5 | no scale effect | rejected |
| S3 | fixed voxel 0.3 | scale +1.20 %, LOSTs 1 → 10 | rejected |
| S4 | ε 1.0 / max_pts 200 / scan normals | ε 1.0 KAEB-1 0.127; others no effect | led to F5 |
| S5 | `seed.graph_holdoff` 0.5 | SBB-1 0.474, slide 1.24 m | superseded by F2 |
| S6 | `degeneracy.lambda_min` 0.01 | SBB-1 0.360, PIL-2 worse | rejected |
| R2 | F2 twist (tw), + decay τ 1 s (twd) | SBB-1 0.439 / 0.335, slide 0.70 / 0.25 m, LOSTs 14 → 2 | twd kept |
| R2 | F5 gain 3 / 10 (cap 1.0) | KAEB-1 0.194 / 0.158, 8/8 criteria | to gate |
| R3 | F5 gain 10, cap 0.25 / 0.1 (+F2) | cap 0.1: KAEB-1 0.180, PIL-1 0.086, SPX-2 +1 %, ROOT-1 yaw p99 1.55° (uncapped 3.73°) | cap 0.1 to gate |

**Gates (31 missions vs pm8; F = FAST-LIO2):**

| Arm | LOSTs | geo-mean ATE / F | median debug ATE | worst debug regression | 0.1 s median | 30 s yaw p99 | NEES mean (median) | new FA (STRIDE / GT glitch / unclear) |
|---|---|---|---|---|---|---|---|---|
| pm8 (base) | 32 | 1.212× | 0.130 | – | 8.39 mm | 1.41° | 1.00 | – |
| g_tw (F2) | 14 | 1.187× | 0.135 (SBB-2 +3.7 %) | KAEB-1 +5.5 % | 8.39 | 1.41° | 1.00 | 0 / 1 / 0 |
| g_ad3 (F2 + F5 g3) | 9 | 1.130× | 0.132 | ETH-3, SPX-2 +12–14 % | 6.99 | 1.59° | 0.78 | 0 / 1 / 0 |
| g_ad10 (F2 + F5 g10) | 11 | 1.285× (artifacts) | 0.140 | SPX-2 +22 % | 6.68 | 1.49° | 0.76 | 0 / 6 / 0 |
| **g_ac10 (F2 + F5 g10 cap 0.1)** | **10** | **1.064×** | **0.130** | **none > 10 %** | **5.77** | **1.43°** | **0.63** | **0 / 8 / 1** |

g_ac10 debug ATE (pm8 → g_ac10, F): KAEB-1 0.372 → 0.180 (0.129), SBB-1 0.640 → 0.335 (0.250),
KAEB-3 0.373 → 0.294 (0.236), HIL-1 0.373 → 0.318 (0.310), ETH-1 0.125 → 0.075 (0.100),
SNOW-3 0.066 → 0.047 (0.053), HEAP-1 0.078 → 0.073 (0.058), PIL-1 0.129 → 0.086 (0.156),
PIL-2 0.213 → 0.173, ARC-3 0.287 → 0.212 (its tier-C 7.6 → 9.7 m is the chain artifact). Worst:
LEICA-2 0.571 → 0.594 (+4 %), ROOT-1 0.584 → 0.597 (+2 %). Wins vs F: 11 → 13 of 27 (tier C),
14 → 15 (debug). Of the 7 real losses in §9, ETH-1 and SNOW-3 now beat F and HIL-1 is level. Per-direction NEES p95 medians fall in all six directions
(e.g. tx 0.96 → 0.42): the errors shrank and Σ did not, so the factor is more conservative. Fault
suite: 0 false accepts, degenerate recall 1.00 (corridor, open field). The p99 timing failure
(TRIM-1 161 ms) was CPU contention: a solo rerun gave the same output hash and reg p99 16.6 ms
(base 15.3). The unclear false accept (ARC-1 85.8 s, NEES 49) lies in a window where the robot
turns 3–5° per 0.1 s and GT and the robot estimator disagree by 0.6°; STRIDE's step equals the
baseline's to 0.02°. Defaults now: `seed.graph_twist_fallback` true, `seed.fallback_decay_tau` 1,
`knn.adaptive_gain` 10, `knn.adaptive_max` 0.1 (DECISIONS I61, I62).

Verification of the new defaults: no `--set` reproduces g_ac10's output hashes (KAEB-1, TRIM-1);
`scripts/test.sh` 116/116. anymal_c sim bags (`bag_suite.py --robot anymal_c`, GT `/sim/raw/odom`; old
defaults reproduce the I60 check bit-identically): 0 false accepts, NEES 1.86 → 1.35, RPE mean 0.133 →
0.141 %, median 0.121 → 0.115 %, max 0.68 → 0.54 %; warehouse 0.113 → 0.095, outdoor yard 1 0.125 →
0.166 (F5 alone; F2 is inert without graph odometry). Do not evaluate these bags against
`/ground_truth/odom`: it produced 9 "false accepts" on identical output.

Open: G2 κ re-tune is not needed for safety (NEES fell); tightening κ to give the backend more
information would be a separate, rule-2-sensitive change. Remaining gaps to F: KAEB-3, HIL-1, SBB-1
(structure / long-horizon, cause D), plus the camera/leg-deferred list in §10.
