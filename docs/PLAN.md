# Implementation plan and status

Approved 2026-11-21. Updated at every phase commit. Spec: [DESIGN.md](DESIGN.md);
decisions/interpretations: [DECISIONS.md](DECISIONS.md).

## Status

| Phase | Scope | Gate | Status |
|---|---|---|---|
| 0 | Context docs, Docker image, workspace, vendored small_gicp + patches, lo_msgs, skeletons, scripts | Image builds, workspace builds, unit tests run | done (CI workflows land with phase 4) |
| 1 | Core LO: S0, S2, S5, S6, S8, lo_replay, lo_synth basics | No divergence, RPE ≤ 2% (synthetic room, outdoor_yard bags) | done (2026-11-22) |
| 2 | Deskew + self-filter: S1, S3, S4, bias estimator, URDF kinematic model | RPE ≤ 1% on trotting bags | done (2026-11-22): all 25 bags ≤ 0.154% |
| 3 | Integrity, covariance, LoFactor, adapter, demo graph, evaluate.py, κ/λ_min tuning | Mean NEES ∈ [4, 9], 0 false accepts | done with a recorded deviation (2026-11-22): 0 false accepts on 25 bags, mean NEES 2.2 (conservative; band not reachable together with 0 false accepts on sim data, I32) |
| 4 | State machine, watchdogs, black box, lifecycle + supervisor, fault injector + suite, sanitizers, soak | Fault suite green, memory flat ±5% | done (2026-11-22): synthetic + bag fault suites 0 false accepts (I35), ASan/UBSan/TSan green on CI, 8 h soak RSS flat (0.00 %) |
| 5 | lo_sim Gazebo rig + scenes, Orin tooling, TUNING.md | Full acceptance table on x86 (Orin timing reported only) | done on x86 (2026-11-22); Orin timing left for the robot |
| I | Integration readiness: INTEGRATION.md, robot template, out-of-tree consumer + CI check | External workspace builds against `install/` and consumes live factors | done (2026-11-23): `check_consumer.sh` PASS (yard 1, 40 s: 262 factors, 0 unmatched / rejected / chain breaks) |

## Remaining (needs the robot / Orin)

1. Orin: done on sim data (2026-11-27 / 2026-12-02, results log): synthetic + replay + live
   node timing, full lo_core/lo_synth tests. Left: isolcpus + SCHED_FIFO (optional), a real
   STRIDE arm64 image once the Orin has >= 15 GB free, and timing on real Mid-360 scans.
2. Real Mid-360 bags with ground truth: `time_offset.py` for `imu.time_offset` (the sim value
   −2.25 ms is the emulated driver latency, I34), then κ / floor / λ_min per TUNING.md (I32).
   GrandTour stand-in **done** (2026-12-05, results log below): skew fix (I43), benchmark (I44),
   tuned `anymal_d_grandtour.yaml` (I45, I46), silent IMU fallback at request times fixed (I48),
   graph-odometry consistency check (I49): 0 false accepts attributable to STRIDE on the tuning
   and held-out sets (the 3 + 1 left are GT glitches). Open: (a) Σ is conservative (mean NEES
   ~1.4; the rate term cannot come down without false accepts); (b) S7 for
   requests just past a scan end (I47); (c) `imu.time_offset` on the real robot still from
   `time_offset.py` or the gyro-vs-GT method (TUNING §2).
   2026-12-06: diagnosis vs FAST-LIO2 and the `lo_lio_example` IMU+LiDAR backend (I50–I52);
   open: a drift- and dynamic-object-safe persistent map is the remaining lever (I52).
   2026-12-08: persistent 1 km map + witness feedback + moving-object re-solve (I54–I57, branch
   `feat/persistent-map`) passes the GrandTour gate and is on by default (I60). Open: LOSTs
   20 → 32, Orin p99 (est. ≈ 65 ms on the sim bags, ≈ 95 ms on KAEB-1 vs the 50 ms budget;
   `map.persistent: false` is the fallback), LIO_REPORT §8.3.
3. Integration into a real backend (e.g. `factor_graph_estimator`) is done in that repo by its
   owner, against [INTEGRATION.md](INTEGRATION.md); STRIDE is not a FAST-LIO drop-in (I40).
4. PR #1 `feat/stride-lo` → `main` opened 2026-11-23 (https://github.com/Avnish2105/stride-lo/pull/1); merge is the owner's call.

## Results log

(numbers per phase: RPE, NEES, availability, timing, false accepts)

- **Accuracy screens → twist seed + shape-adaptive point covariance on by default** (2026-12-09,
  branch `feat/accuracy-screens`, I61, I62, LIO_REPORT §10.4). 10 one-knob screens, 3 code arms,
  4 gates on the 31 clean-GT missions. Gate g_ac10 vs pm8: per mission 1.212× → 1.064× FAST-LIO2
  ATE (13/27 better, was 11), median ATE 0.131 → 0.131 m, 0.1 s error 8.39 → 5.77 mm, 30 s yaw
  p99 1.41 → 1.43°, LOSTs 32 → 10, KAEB-1 0.372 → 0.180 m, SBB-1 0.640 → 0.335 m, mean NEES
  (median) 1.00 → 0.63, 0 STRIDE-caused false accepts (8 GT glitch, 1 unclear), fault suite 0
  false accepts, recall 1.00, laptop p99 unchanged (solo rerun); anymal_c sim bags 0 false accepts,
  RPE mean 0.133 → 0.141 % (median 0.121 → 0.115), NEES 1.86 → 1.35; 116/116 tests. Rejected: global `plane_eps` 0.2
  (structured missions, crowd scene), insert distance, fixed voxel, `lambda_min` 0.01.

- **Persistent 1 km map + moving-object re-solve** (2026-12-08, branch `feat/persistent-map`,
  I54–I57, LIO_REPORT §8). Opt-in, flag-off bit-identical. 31 clean-GT missions (pm8): 0
  STRIDE-caused false accepts, 0 lost tracks, raw ATE median 0.310 → 0.131 m (FAST-LIO2 0.232),
  per mission 1.36× → 1.09× FAST-LIO2 (15/31 better), 0.1 s 10.7 → 10.6 mm, B ATE 0.441 → 0.362 m,
  LOSTs 20 → 32 (SBB-1, HIL-1), peak RSS 226 → 597 MB, laptop p99 33–55 ms alone (re-bin spikes
  ≤ 140 ms). Sim: departing / walking train 2 / 216 → 0 false accepts; lying witnesses 0 accepted.
  Tests: 109/109. Made the default (I60); GPS-denied sim bags with it: RPE 0.132 → 0.133 %,
  0 → 0 false accepts, t_p99 23.1 → 37.1 ms laptop.

- **Long map 300 s** (2026-12-07, branch `feat/long-map-300s`, I53, LIO_REPORT §7). Opt-in
  `long_map.enable`, default off (flag-off output identical on 7 bags vs 3b03b9b; tests 98/98).
  31 clean GrandTour missions: 0.1 s 10.7 → 10.4 mm, tier-B ATE 0.441 → 0.368 m, raw ATE 0.310 →
  0.312 m, SBB-1 2.49 → 0.42 m, LOSTs 20 → 16, 1 STRIDE-caused false accept (KAEB-1) → **gate
  failed** (also at 90/180 s). Timing x86 pinned p50/p99 11.1/26.0 ms (baseline 8.2/20.8), peak
  RSS +77 MB. Proposed next step: decoupled correction (§7.5).

- **Phase 0** (2026-11-22): `stride-lo:dev` image builds (6.75 GB: Jazzy, GTSAM 4.3.0, Livox SDK2 +
  driver, Sophus 1.22.10, Gazebo Harmonic). small_gicp v1.0.1 vendored, 4 patches apply.
  `lo_msgs` builds. Note: `LoFactor.T_ij` is spelled `t_ij` (ROS 2 lowercase field rule, I11).
- **Phases 1–2** (2026-11-22). lo_core S0–S9 + state machine + covariance + emitter, lo_synth,
  lo_ros node, lo_tools (replay, evaluate, fault injector, bag suite, soak). 48 unit/synthetic
  tests green (zero allocations after warm-up, bit-identical determinism).
  - Synthetic (13 scenarios, 0 false accepts): room RPE 0.097 %, warehouse 0.069 %, crowd
    0.090 %, turn180 0.062 %, stairs 0.081 %; corridor / open field DEGRADED by design.
  - GPS-denied sim bags, 25 runs (`bag_suite.py`, requests = keyframe stamps + 5 ms, NEES vs
    1 kHz truth, κ = 20). Progression of the same suite while fixing (DECISIONS I1, I23–I30):

    | suite | RPE mean of bags | deg/m | mean NEES | false accepts | availability | LOSTs |
    |---|---|---|---|---|---|---|
    | v1 first run | 1.165 % | 0.0153 | 6.30 | 547 | 0.925 | 142 |
    | v2 sim calibration, graph gate, late requests | 0.191 % | 0.0085 | 4.09 | 158 | 0.994 | 1 |
    | **v3** lever-arm deskew, velocity baselines, freeze | **0.125 %** | **0.0081** | 3.06 | 1 | 0.999 | 0 |
    | FAST-LIO on the same segments | 0.255 % | 0.0230 | – | – | – | – |

    v3 per bag: RPE 0.085–0.154 %, availability 0.999, 0–1 rejects, 0 LOSTs; yard NEES 2.8–3.1,
    rough 2.5–4.3 (Σ conservative: κ tuning is phase 3). Timing on the x86 laptop (2 threads):
    median 10.1 ms, p99 18.5 ms (Orin to be measured).
- **Phase 3** (2026-11-22). lo_gtsam_adapter (LoFactor → BetweenFactor<Pose3>, body-frame change,
  ChainTracker) with GTSAM tests (marginal = Σ, Mahalanobis of the right perturbation, adjoint =
  lo_core's), lo_graph_demo (NodeRequests every 100 ms on IMU stamps, iSAM2). Covariance:
  weak-direction term (I31).
  - κ sweep, 6 bags (weak term on): κ 20/8/5 → NEES 2.6/3.2/3.4, false accepts 0/3/3; half floor,
    κ 20/10 → NEES 5.6/7.4, false accepts 20/60. Kept κ = 20 + spec floor (I32).
  - 25-bag suite v4: RPE 0.125 %, 0.0081 deg/m, availability 0.999, **0 false accepts**, mean
    NEES 2.22 (1.74–3.36), t_med 10.6 ms / p99 19.8 ms.
  - Live: `live_check.sh` (ros2 bag play --clock → lifecycle node + supervisor ↔ lo_graph_demo),
    yard 1, 60 s: RPE 0.175 %, NEES 2.29, 0 false accepts, all factors on graph nodes.
- **Phases 4–5** (2026-11-22).
  - CI on GitHub Actions (image, Release -Werror, 62 tests, fault suite, clang-tidy), sanitizers
    ASan/UBSan/TSan: green. First run found an uninitialised `degenerate_directions` (fixed).
  - Soak: 8.01 h of synthetic data in one pipeline, 287 804 scans, RSS 238.7 → 238.7 MB (spread
    0.00 %), 0 false accepts, 0 LOSTs, t_med 4.5 ms / p99 6.6 ms.
  - Bag fault suite (rough 1): 0 false accepts on all 7 faults after the gyro-less deskew rotation
    floor (I35), except PTP drift, which needs the PTP monitor / skew check on hardware.
  - Final 25-bag regression (suite v5): RPE 0.125 %, 0.0081 deg/m, availability 0.999,
    0 false accepts, mean NEES 2.22, t_med 10.3 ms / p99 19.0 ms.
  - lo_sim live: headless room RPE 0.108 %, Gazebo crowd 0.076 % (GUI run: 0.083 %), 0 false
    accepts.
- **Demo, Gazebo fix, integrity fix** (2026-11-23, after PR #1).
  - VS Code status-bar buttons (Launch / Build / Test / Screen / Stop, `.vscode/tasks.json`) and a
    shared virtual screen (`scripts/screen`: Xvfb :99 → noVNC on port 6080) that the user and
    Claude both see. The host desktop icon and the GPU compose override are retired.
  - Gazebo LOST: rig release timing + Gazebo clock + software-GL CPU load (I37). Live crowd with
    Gazebo GUI + RViz + recording: availability 0.170 → 0.966, LOSTs 20 → 1 (the scenario's own),
    clock_unstable rejects 1126 → 0, false accepts 3 → 0, RPE 13.4 % → 0.095 %, NEES 1.49.
  - Long-gap recovery no longer bridges the gap with a factor (I38, `recovery.max_bridge` 2 s).
    Crowd + clock_jump faults (5 cases): false accepts 4 → 0, availability −0.001 at most.
    25-bag suite v6: identical to v5 on every bag (RPE 0.125 %, NEES 2.22, 0 false accepts,
    availability 0.999; timing not comparable, run under load). Synthetic + fault suites:
    0 false accepts. 62 tests green.
  - `lo_graph_demo` no longer dies on an ill-posed new chain (I39).
- **Integration readiness** (2026-11-23). `docs/INTEGRATION.md` (inputs, outputs, LoFactor
  semantics, emit modes, GTSAM recipe, FAST-LIO migration, new-robot checklist, validation
  status), `config/robot_template.yaml` (loads from any path with `config:=`; with no TF it stops
  at configure with an actionable extrinsics message), `examples/minimal_backend` built out of tree
  on the `install/` underlay by `scripts/check_consumer.sh` (also a CI step). Export gap fixed:
  `lo_gtsam_adapter` declared `lo_core` only as a test dependency though its CMake needs it.
  Live, yard 1, 40 s, request mode: 262 factors accepted, 0 unmatched, 0 non-SPD, 0 chain breaks.
  New test: all shipped params files (incl. the template) validate with no unknown keys.
  63 tests green. No lo_core change: replay output unchanged.
- **Dev loop** (2026-11-23). No algorithm change. `colcon_defaults.yaml` (Ninja, ccache,
  symlink install, quiet output) shared by the scripts and a bare `colcon build`; ctest runs
  `-j TEST_JOBS` (4); fault suite labelled `slow`, `scripts/test.sh --quick` skips it.
  Laptop, same build: lo_synth tests serial 320 s → `-j4` 101 s (`-j8` 94 s); full `test.sh`
  63 tests ~101 s (was 310–950 s in the logs); `--quick` 50 tests 13 s; Ninja migration
  rebuild 42 s (95 % ccache hits); no-op build < 1 s. Build/test console output 430/1070 →
  ~20/30 lines. CLAUDE.md rewritten (container environment, on-demand docs, long-job rules);
  `docs/ARCHITECTURE.md` expanded into the entry-point mental model.
- **Real-data benchmark: RTK-SLAM dataset** (2026-12-03,
  [benchmarks/rtk_slam/](../benchmarks/rtk_slam/README.md)). Handheld Mid-360, 4 sequences / 2.4 km,
  87 surveyed checkpoints; defaults + `rtk_slam_handheld.yaml` (I41), `lo_replay --arrival stamp` (I42).
  SE3 checkpoint RMSE, STRIDE vs FAST-LIO-SAM (shipped trajectories, official scorer):
  Construction 1 0.242 / 0.220 m, Construction 2 **0.065** / 0.089 m, Stadtgarten 1 2.997 / 0.065 m,
  Stadtgarten 2 5.367 / 0.077 m. Availability 0.895–0.970, LOSTs 2–21, t_med 6.1–6.5 ms / p99
  13.8–18.0 ms. The park error comes from a few rejection episodes that the standalone debug
  odometry carries over (segment RMSE 0.050–0.751 m); 24–73 scans per sequence are lost to a
  clock-skew false positive (check off: Stadtgarten 2 5.37 → 2.09 m). *Stale since I43 (skew fix, 2026-12-05): re-run before quoting.*
- **GrandTour real-data tuning + library comparison** (2026-12-05,
  [benchmarks/grandtour/](../benchmarks/grandtour/README.md)). 49 ANYmal D missions converted;
  8 excluded for degraded GT (three-cornered hat), 32 scored. Tier A medians, STRIDE / FAST-LIO2 /
  KISS-ICP r20: trans 0.1 s 13.7 / 11.8 / 18.5 mm, wrong 1 s intervals 2.4 / 11.5 / 33.9 %,
  diverged 0 / 4 / 0. Tuning (25 missions, 6 held out), false accepts / mean NEES / availability:
  default 2776 / 8.46 / 0.904 → graph gate + rot floor (I45) 479 / 3.58 / 0.910 → condition Σ terms
  + gyro 1° (I46) 21 / 1.46 / 0.909 → request-time fix + standstill 2 mm (I48) **11 / 1.44 / 0.930**
  (LOSTs 126 → 15) → graph check + gyro 0.8° (I49) **3 / 1.40 / 0.930**, all 3 GT glitches; held-out
  446 / 6.48 / 0.905 → 3 / 0.97 / 0.907 (I48) → **1 / 0.96 / 0.907** (a GT glitch). default.yaml unchanged.
  I48 changes lo_core for requests past a scan end; the 4 GPS-denied sim bags still on disk are
  identical before/after (RPE 0.114–0.145 %, 0 false accepts, availability 0.992–1.000). The
  25-bag suite's mcaps are no longer on disk (`/data/bags/batch_1118` holds only metadata).
- **GrandTour diagnosis + LIO backend example** (2026-12-06, branch `feat/lio-backend-grandtour`,
  I50–I52, `benchmarks/grandtour/LIO_REPORT.md`). Current-config STRIDE on 31 clean-GT missions:
  0.1 s 10.7 mm / 0.143° (FAST-LIO2 11.3 / 0.249), tier-B ATE 0.441 m (0.235), raw 0.310 m
  (0.232), 0 vs 4 divergences; 4 false accepts, all GT glitches. Cause: gap scoring (S-tier
  0.262 m) and long-term heading drift (persistent map in FAST-LIO2), not tilt. New
  `lo_lio_example` (Livox IMU preintegration + STRIDE factors, fixed-lag iSAM2): tier-B 0.302 m,
  raw 0.296, coverage 0.993, 0 divergences; with legs 0.271 / 0.230 m. Map TTL 90/300 s rejected
  (false accepts, SBB-1 divergence). Tests: 84/84.

- **Orin, session 1** (2026-11-27). AGX Orin, L4T R39.2, Ubuntu 24.04, gcc 13.3, MAXN +
  `orin_setup.sh` (jetson_clocks, `performance` governor). Native build of small_gicp + lo_core +
  lo_synth only (no ROS/GTSAM, ~70 s). `lo_synth_run`, 2 threads pinned to cores 6,7 (x86
  laptop, same commit, cores 2,3, in brackets):

  | scenario | t_med ms | t_p99 ms | t_max ms | RPE | false accepts |
  |---|---|---|---|---|---|
  | room | 7.3 (5.5) | 10.2 (8.9) | 10.8 (13.2) | 0.074 % (0.097) | 0 |
  | warehouse | 13.6 (8.7) | 17.2 (12.3) | 17.6 (14.8) | 0.068 % (0.072) | 0 |
  | crowd | 7.8 (5.7) | 15.2 (11.4) | 19.4 (15.4) | 0.101 % (0.093) | 0 |
  | turn180 | 5.0 (4.4) | 7.1 (6.8) | 7.3 (8.0) | 0.067 % (0.062) | 0 |
  | stairs | 6.2 (5.0) | 7.8 (7.8) | 8.4 (9.7) | 0.085 % (0.083) | 0 |

  Worst case is 13.6 / 17.2 ms, against the 25 / 50 ms budget. lo_core unit tests 30/30 pass. The 13
  synthetic fault-suite cases that ran before the 180 s limit pass (the last 2 did not run).
  arm64 and x86 outputs differ slightly (accept counts, RPE), so determinism holds per
  machine and is not claimed across architectures. **Open:** the allocation test fails on
  arm64 with 8 allocations inside `Pipeline::process` after warm-up.
- **Orin, session 2** (2026-12-02). The 8 arm64 allocations came from `PointCovariance`: the
  kd-tree `indices`/`nodes` (patch 0003 rebuild) grew whenever a scan had more points than
  any warm-up scan. x86 never hit that size in the test window. They are now reserved from
  `limits.max_registration_points` at construction (I58). Allocation test 0 on both.
  Orin: lo_core 31/31, lo_synth 15/15 (determinism + all 13 fault cases, 198 s). x86 room
  output unchanged (acc 1353, RPE 0.097 %, NEES 1.64): memory reservation only, no
  algorithm change.

- **Orin, session 3** (2026-12-02). Sim bags recreated with `scripts/record_sim_batch.sh`
  (lo_sim headless, 7 scenarios, 7/7 verified, 2.6 GB in `data/sim_bags/`; the GPS-denied bags
  are not on this host). The Orin had 9.9 GB free (GPS-denied image 21 GB), too little for the
  STRIDE image. lo_ros + lo_tools were built in a throwaway `--rm` container of the existing
  `quadruped-ros-jazzy:dev` image (image unchanged), with Livox-SDK2/driver at the Dockerfile's
  pinned commits and no GTSAM (4 min). `lo_replay`, 2 threads pinned to cores 6,7 (x86 in
  brackets):

  | bag | t_med ms | t_p99 ms | RPE | NEES | false accepts | availability |
  |---|---|---|---|---|---|---|
  | room | 7.5 (4.3) | 11.4 (7.2) | 0.092 % (same) | 1.44 (same) | 0 | 0.991 |
  | crowd | 7.3 (4.4) | 14.2 (8.2) | 0.097 % (same) | 1.47 (same) | 0 | 0.977 |

  Live `lo_node` (overlap mode, supervisor, `ros2 bag play --clock`, unpinned) on room:
  `/diagnostics` median 7.7 ms, p99 11.7 ms, max 13.3 ms, 0 dropped scans, TRACKING, 0 clock
  faults. The supervisor retried configure until `/tf_static` arrived, as designed.
  Determinism: the first Orin replay hashed differently from later ones although every
  factor and pose was equal. The cause was uninitialised CDR padding bytes in the replay hash
  (I59), not STRIDE. Fixed: 3/3 Orin runs and 2/2 x86 runs now give the same hash. Orin and
  x86 hashes still differ (floating point across architectures). Counts and metrics are equal.

The plan as approved on 2026-11-21 is kept verbatim in [history/APPROVED_PLAN.md](history/APPROVED_PLAN.md).
