# Tuning STRIDE on a robot

Order matters: timing and extrinsics first, then registration, then covariance. Every step
has a tool, and every change is judged by numbers (before and after, on the same bags). Most parameters
live in `src/stride_ros/config/<robot>.yaml` (defaults in `default.yaml`; every parameter with its range,
units and user/expert level is in [parameters.md](parameters.md)).

## 0. Record the bags

Record `/livox/lidar`, the IMU used for deskew, `/joint_states`, `/tf_static`, and the graph
odometry if the backend provides it. Include ground truth where you can (motion capture, a
surveyed loop or a total station). Start every bag with **≥ 2 s of standstill** if you can: a
cold INIT then takes 1 s and estimates the gyro bias at rest. Without one, INIT starts from motion
after `init.moving_after` (2 s) without a still stretch of `init.moving_restart` (0.5 s), from the
motion seen since (DECISIONS I76, I78, I79: a pause before a stand-up restarts the clock, so INIT does
not start inside the stand-up; single still scans of a slow walk do not). Include fast turns and rough-terrain walking: the timing errors only show there.

## 1. Extrinsics and frames

`extrinsics.source: tf` reads `base → frames.lidar` and `frames.lidar → frames.imu` from
`/tf_static` (URDF). Check that the LiDAR mount's pitch and the lever arm are right: deskew rotates
points about the base origin with that lever arm (DECISIONS I28).

## 2. Clock and time offsets

- PTP: wire a PTP monitor to `topics.ptp_offset` (Float64, s); the limit is `clock.max_offset`
  (2 ms). The arrival-based skew proxy (`clock.check_skew`, `clock.max_skew`) assumes a stable
  transport-latency floor. Measure the floor first (I1): on the ANYmal C Gazebo sim it wandered by
  13 ms, so the proxy is off there. The floor also moves with host load: big LiDAR messages are
  delivered later on a busy CPU (stride_sim with the Gazebo + RViz GUIs in software GL: 8.7 ms
  spread, I37). Prefer raising `clock.max_skew` above the measured spread to switching the
  proxy off: off, a 50 ms LiDAR clock offset produced 38 false accepts on the crowd scene.
  Running STRIDE on a simulator's `/clock`: the clock source must be smooth (a jittery
  Gazebo `/clock` was what drove stride_sim LOST, I37).
- `recovery.max_bridge` (2 s): a recovery after a longer gap since the last accepted scan
  starts a new chain instead of emitting a bridging factor (I38). Raise it only with a fault
  suite showing 0 false accepts across long gaps.
- **IMU time offset** (`imu.time_offset`): replay once, then run
  ```bash
  ros2 run stride_tools lo_replay --bag BAG --robot ROBOT --out out
  ros2 run stride_tools time_offset.py out BAG --imu /livox/imu      # LO as reference, no GT needed
  ```
  and set `imu.time_offset` to the printed value. Check `imu.sample_convention`
  (`instant` | `interval_mean`). The tool's minimum must be sharp: ±0.5 ms should change the
  RMS visibly. On the ANYmal C Gazebo sim it gives −2.25 ms with LO alone, the same as with ground
  truth.
  On real data the LO-referenced minimum can be flat (GrandTour Mid-360: +0.5..+2 ms, no sharp
  minimum). With ground truth, cross-correlate the gyro with the GT angular rate instead: there
  the IMU stamps were 9.0–9.5 ms late (`time_offset: -0.0095`), and with it the LiDAR-vs-GT
  rotation minimum sat at 0 ms (DECISIONS I44).
- `scan.time_offset` (LiDAR stamps) should be 0 with PTP. A sweep (`--set scan.time_offset=…`)
  with ground truth shows it.
- `scan.time_quantum` is for simulators that render geometry at a fixed rate. Keep it 0 on
  real sensors.

## 3. Registration and integrity

- Watch `rejects:` in the `lo_replay` summary (`--verbose` prints each scan, with seed deviation
  and step sizes). Healthy bags have 0–1 rejects per few minutes.
- `gicp.freeze_after` (10) of 15: rejects for `not_converged` with high inlier ratios mean
  correspondences oscillate; lower it.
- `degeneracy.lambda_min` (0.02): from the `emin` column (normalised point-to-plane eigenvalue)
  on corridor / open-field bags. Degenerate geometry is below it, normal geometry several times
  above it.
- Graph gate (`seed.graph_max_dev` 0.15 m/s over a ≥ 0.4 s window, `seed.graph_holdoff` 2 s):
  `graph_gated` in `summary.json` should be 0 on bags where the backend is healthy.
  Give STRIDE the backend's odometry (`topics.graph_odom`) whenever it exists: without it the
  translation seed and deskew velocity come from LO itself, and that loop is the least reliable
  mode (GrandTour ETH-1: 92 LOSTs / 764 false accepts without, 3 / 158 with). Size the gate to
  the backend's real error, not the default: the ANYmal estimator is good to ~8 mm per 0.1 s, and
  the 0.15 m/s gate kept dropping it (GrandTour: `graph_max_dev` 0.5, I45).
- While the graph's pose is gated, its twist still seeds if it agrees with LO's observed velocity
  (`seed.graph_twist_fallback`, I61); `translation_from_twist` scans are that case. Without any
  graph, the LO-velocity fallback decays in unobserved directions with `seed.fallback_decay_tau`
  (1 s). Set it to 0 only on a robot whose platform / corridor axis really keeps moving at constant
  speed with no graph odometry.
- A graph pose jump inside one scan interval can pass the gate and seed the solve far off. A scan
  rejected for `seed_deviation` is then checked against LO's own velocity and kept as
  fallback-seeded, with a wider Σ, if that predicts it (`integrity.seed_dev_lo_check`, I70).
- Set the gap terms (`cov.gap_rot_deg_per_s`, `cov.gap_trans_per_s`; GrandTour 5 °/s and 0.5 m/s,
  I46) on a real robot. Besides widening factors that span rejected scans, the rotation term lets
  the gyro check tolerate one bad gyro interval (an impact) after a reject instead of
  rejecting every later scan (`integrity.gyro_gap_scale`, I71). At 0 that does nothing.
- Keep `voxel.rebin_on_reject` on (I72): after a reject the map is re-binned to the current
  voxel size, so a size change at the reject does not keep the inlier share below its limit.
- Point covariance shape (`knn.adaptive_gain` 10, `knn.adaptive_max` 0.1, I62): crisp planes keep
  `knn.plane_eps`, rough neighbourhoods (foliage, gravel, blobs) get up to `adaptive_max`. Too much
  rounding (cap 1.0) cost heading in structured scenes (ROOT-1 yaw slips); a global `plane_eps`
  0.2 broke structured missions and the crowd fault scene. Re-check the 0.1 s error and the
  per-direction NEES (`evaluate.py` `nees_dir_p95`) after changing either.

## 4. Covariance (κ, floor, weak directions)

Run the bag set with ground truth and read the table:

```bash
ros2 run stride_tools bag_suite.py results BAG_DIR... --robot ROBOT --gt /ground_truth/odom
```

- **False accepts must be 0** (NEES > 40). This outranks NEES calibration (hard rule 2).
- `evaluate.py --kappa K` prints a κ suggestion for mean NEES 6. Lower κ only while false
  accepts stay at 0. On the sim bags they rose as soon as κ dropped (DECISIONS I32).
- `cov.floor_*` (spec: 0.05°, 5 mm) protects the tail. Change it only with real ground truth.
- `cov.weak_lambda` / `cov.weak_sigma` add variance along weakly observed directions (I31). If
  false accepts sit in feature-poor scans with `emin` just above `lambda_min`, raise
  `weak_sigma`.

- **Check the ground truth first.** A noisy GT inflates NEES and makes Σ look too small. With
  two estimates besides GT (e.g. STRIDE and the robot estimator), a three-cornered hat gives
  each source's own per-interval noise; drop missions whose GT noise is not well below STRIDE's
  (GrandTour: 8 of 49, `data/grandtour/three_hat.json`).
- **Find where the false accepts are** before turning a global knob: split them by flag
  (`SEED_NO_GRAPH`, `SPANS_GAP`, `AFTER_RECOVERY`), terrain and turning rate. A global floor or κ
  that covers a condition-specific tail makes every other factor needlessly wide. The
  condition-specific knobs (all off by default, DECISIONS I46):
  - `cov.rate_rot` / `cov.rate_trans`: σ grows with the rotation LO itself registered in the
    scan period (rotation-induced deskew/registration error; not gyro information, rule 1);
  - `cov.seed_fallback_scale`: Σ × this when the graph seed was gated and LO's own velocity
    seeded the scan;
  - `cov.gap_trans_per_s` / `cov.gap_rot_deg_per_s`: gap-spanning and after-recovery factors
    grow with the interval;
  - `cov.degenerate_leak`: part of a degenerate direction's variance spread to the others
    (the axis itself is estimated).
  - `cov.graph_check_min` / `cov.graph_check_scale` (I49): translation σ covers the difference
    between LO's step and the graph odometry's step when it exceeds the threshold. Size the
    threshold from the `graph=` column of `lo_replay --verbose` on good scans (p99.9).
- **Drift and moving-object features** (DECISIONS I54–I57, on by default since I60):
  `map.persistent=true; seed.graph_gate_observable=true; cov.graph_check_min=0.04;
  cov.graph_check_rot_min_deg=0.4; witness.resolve=true; limits.map_fine_capacity=1500000;
  limits.map_coarse_capacity=300000` (about 0.3–0.4 GB more memory, more time per scan). Set
  `map.persistent: false` for the 30 s map, e.g. if memory is tight (the `jetson_orin` preset).
  - `map.persistent`: a FAST-LIO-style map that remembers a 1 km cube (`map.cube_half` 500 m).
    `map.confirm_scans` / `map.confirm_span` keep only content seen in that many scans over that
    span. The default 1 / 0 s keeps everything, which was the most accurate on GrandTour.
    `map.carve_*` removes old content that newer rays pass through. The guard
    (`map.guard_old_share`, `map.guard_scale`) widens Σ by the pull of old content.
  - Re-binning stays on. Freezing the voxel size, capping it (`map.rebin_max_voxels`) or rate
    limiting it lost track or LOSTs on KAEB-1/3 and PIL-1. A re-bin of a large map is the slowest
    scan (100–300 ms laptop).
  - `witness.resolve`: size `witness.resolve_max_degenerate` at 1. With 0, every train re-solve
    was refused. With more, a floor-and-ceiling-only scan "agrees" with any witness.
- **Before blaming STRIDE for a false accept**, compare it with a third source:
  the GrandTour data tool `fa_vs_bridge.py` (gitignored `data/grandtour/tools/`) shows whether GT disagrees with both STRIDE and the
  robot estimator (a GT glitch) or STRIDE disagrees with both. Size `integrity.gyro_rot_max_deg`
  from the `gyro=` column on good scans (GrandTour p99 0.24–0.69°, limit 0.8°).

### Recalibrating the covariance from a bag

Every emitted covariance is a sum of terms, each a fixed matrix times a coefficient from the
config. `bag_suite.py --sigma-terms` records those terms per factor (a `<bag>.sigma.bin` next to
each output bag). With them, `sigma_calibrate.py` recomputes the NEES of every factor for any
coefficients in milliseconds, so no new replay is needed per candidate:

```bash
ros2 run stride_tools bag_suite.py cal BAG_DIR... --robot ROBOT --config MY.yaml \
    --gt /ground_truth/odom --keep --sigma-terms
ros2 run stride_tools sigma_calibrate.py cal --config-values MY.yaml \
    [--ref /robot/odom --ref-bags BAG_PARENT_DIR] --fit
```

- It prints mean NEES, per-direction p95, false accepts and the worst factors at the current
  values, then (`--fit`) the most informative κ, `cov.floor_*` and `cov.rate_*` that keep
  0 factors above 40, every factor below `--max-nees` (default 22, a margin for unseen data) and
  per-direction p95 ≤ 3.84. Score other values with `--set key=value`.
- `--ref` names an independent estimate in the input bags (e.g. the robot's own odometry). A
  factor's NEES is then the smaller of its NEES against GT and against that estimate, so a GT
  glitch the robot estimate does not share does not bind the fit. Without it, check the worst
  factors by hand as above.
- The rare-condition terms (gap, seed fallback, degenerate leak, weak directions, graph/witness
  coverage, old-map guard) are not fitted: keep them as they are.
- Fit on most bags, then score the rest with `--set` before adopting the values. Switching
  `--sigma-terms` on does not change the output (same hash).
- GrandTour (DECISIONS I73): mean NEES 0.73 → 1.33 at 0 STRIDE false accepts, with κ 31,
  floor_trans 2.5 mm, rate_rot 0.065, rate_trans 0.225. The heavy tail (yaw during fast turns)
  limits it: no setting with 0 false accepts reaches mean NEES 3.

## 5. Jetson Orin

`src/stride_ros/scripts/orin_setup.sh` (nvpmodel MAXN, jetson_clocks, performance governor).
Pin the node with `runtime.cpu_affinity` and optionally `runtime.sched_fifo_priority`. Check
`/diagnostics` timing: median ≤ 25 ms, p99 ≤ 50 ms (x86 laptop reference: 10.6 / 19.8 ms).
If memory is tight, launch with `compute:=jetson_orin`: the 30 s map instead of the 1 km
persistent map, 256 MB instead of 597 MB peak memory, about 5–9 % more drift. It does not
measurably cut time; for that see [limitations.md](limitations.md#compute-budget-and-jetson-orin).
