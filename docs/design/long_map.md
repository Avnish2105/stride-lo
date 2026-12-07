# Long map: a safety-checked, long-lived local map (opt-in)

Status: implemented on `feat/long-map-300s`, **off by default** (`long_map.enable: false`).
Decision record: DECISIONS I53. Measurements: `benchmarks/grandtour/LIO_REPORT.md` §7.

## 1. Why
STRIDE's map forgets a place 30 s after it was last matched (`map.ttl`). On GrandTour that is
the main remaining gap to FAST-LIO2: heading drift (0.66°/100 m) turns into position error because
nothing anchors a revisit (LIO_REPORT §1). Making the map live longer (`map.ttl` 300 s) closes
the gap (raw ATE 0.310 → 0.223 m) but breaks the safety rule (I52):
- **moving objects** (trains, crowds) stay in the map and are matched later;
- **stale drift**: the old map was built at a pose that has since drifted; matching it gives a
  tight Σ around a pose that jumped, so the factor across the jump is confidently wrong;
- **self-reinforcement**: a wrong pose is inserted and becomes the reference for the next scan.
SBB-1 (railway station) diverged 2.5 → 66 m; 5 more false accepts appeared.

Goal: the drift gain of a 300 s memory with a worst case equal to today's 30 s STRIDE.

## 2. Current structure (unchanged by this feature)
`LocalMap` (`map/local_map.hpp`) = two `small_gicp::FixedIncrementalVoxelMap<MapVoxel>`
(patch 0001): fine 0.5·v (600k voxels) and coarse 4·v (80k). Preallocated pool + open-addressing
hash (linear probing, backward-shift delete), dense deterministic order. A voxel holds running
sums (mean, covariance, normal) of ≤ 20 contributions. `touch()` refreshes `last_hit` for matched
voxels; `removeStale()` once per second drops voxels unseen for `ttl` or beyond `radius`; LRU
eviction when full. Registration (S6): coarse GN on 4·v, then projected fine GN on 0.5·v with the
Geman-McClure kernel, convergence and blow-up checks, degeneracy projection (I5). S7 checks give
ACCEPT / DEGRADED / REJECT and Σ = κσ̂²H⁻¹ + inflations. S8 inserts accepted scans.

## 3. Proposed structure
**Two tiers.** The *recent map* is exactly today's map and code path; every scan is registered
against it first and that result (T_r, Σ_r) is always available as the fallback. The *long map*
(`map/long_map.hpp`) is one more `FixedIncrementalVoxelMap<LongVoxel>` at a fixed leaf
(`long_map.voxel`, 0.4 m; not re-binned with v) plus a ring of submap records.
- A **submap** closes every `submap_time` (15 s) or `submap_dist` (15 m). Record: id, anchor pose,
  creation time, path length at creation (drift model input), state, pass/fail counters.
- A **long voxel** = MapVoxel sums + `hits`, `misses` (u16), first/last observation stamp,
  observation count, owning submap id, flags. Coordinates are deduplicated: memory scales with
  area, not time.
- Voxels whose submap is older than `horizon` (300 s) are removed once per second. When the pool
  is full the oldest submaps' voxels go first, then LRU. Nothing is allocated after construction.

**Memory budget.** LongVoxel ≈ 160 B, FixedVoxelInfo 24 B, hash 2 × 4 B per voxel ⇒ ≈ 190 B/voxel.
Coverage at 0.4 m: a 300 s walk at 1 m/s with an ≈ 80 m wide swath of ground and structure is
≈ 150–300k occupied voxels plus candidates; capacity `limits.long_map_capacity` = 400k ⇒ ≈ 76 MB,
allocated only when the feature is enabled (capacity 1 otherwise). Submap table: 64 records.
Registration scratch: `limits.long_map_reg_points` (4000) factors.

## 4. Safety checks and where they hook in
Hook: `Pipeline::handleTracking`, after Σ_r is final and before S8, only for verdict ACCEPT (not
DEGRADED, RECOVERING or any fallback flag).

| # | check | effect when it fires |
|---|---|---|
| B1 | **clean-data gate**: a scan feeds the long map only if ACCEPT, no deskew/IMU/seed fallback, no graph-check inflation, long-map gate not failed | scan goes to the recent map only |
| B2 | **persistence filter**: a voxel is a candidate until seen in ≥ 5 scans spanning ≥ 3 s | candidates are never matched |
| C1 | **ray carving**: ≤ 512 rays per clean scan (deterministic phase rotating scan to scan; 3D DDA at the long leaf, stops 1 voxel + 1 % of the range before the hit; a miss only if the ray passes within half a voxel of the voxel mean and does not graze its surface); hit/miss counters halve when their sum exceeds 1000 | voxel unusable if misses ≥ 3 and > 0.5·hits, removed if ≥ 2·hits |
| G1 | **overlap**: long-map correspondences at T_r | < 300 or < 5 % of the subsampled points ⇒ long map not used this scan |
| D1 | **age-aware noise**: σ = rate × path length since the submap was built (0.66°/100 m, 1 m/100 m); in the χ² gate (E3) in full, in the cost as `drift_weight`·(σ_t² + (σ_yaw·r)²)·I per voxel (default 1) | old voxels pull weakly; drift beyond the model is refused |
| E0 | **association** (`long_map.association`): `long_first` (default) uses a usable long voxel wherever one is within the gate (persistent-map behaviour), `nearest` the closer of the two tiers, `recent_first` long voxels only where the recent map has nothing | see §6 for why not recent-first |
| E4 | **per-submap residuals** (evaluated even when the solver did not converge): signed point-to-plane mean |μ| > max(2 cm, 3σ/√n) or submap inlier ratio < 0.5 | T_r; submap blacklisted 50 scans |
| G2 | **convergence**: long GN (≤ 8 iterations from T_r) must converge, no blow-up, inlier ratio ≥ 0.5 | T_r, Σ_r; contributing submaps blacklisted |
| F1 | **degeneracy**: δ = log(T_r⁻¹T_l) projected onto directions observable in both H_r and H_l (only clean ACCEPT scans are eligible, so H_r is never degenerate in practice; the projection guards H_l) | no long-map motion along degenerate axes |
| G3 | **LiDAR-only motion prior**: constant-velocity prediction from STRIDE's last two poses; T_l off by > 0.1 m / 2° while T_r is not | T_r, Σ_r; contributing submaps blacklisted |
| E3 | **χ² consistency**: Pδ against Σ_r + Σ_l + Σ_drift (expected drift of the contributing submaps × their correspondence share), 6 dof, p = 0.999 | T_r, Σ_r; contributing submaps blacklisted |
| E6 | **probation**: a blacklisted submap is re-scored at the accepted pose once its blacklist ran out (never in the cost) | 5 consecutive passes to return, a failure restarts the blacklist |
| G4 | **gain and rate clamp**: applied correction = 0.05·Pδ, at most 2 mm / 0.02° per scan | drift removed gradually, jitter damped; bounds the 0.1 s error |
| E5 | **Σ policy**: every factor covers the corrections applied inside its span: Σ += 9·(Σ‖δ_rot‖)²·I_rot, 9·(Σ‖δ_trans‖ + Σ‖δ_rot‖·‖t_base_lidar‖)²·I_trans (isotropic, ≥ 9·δδᵀ) | Σ is never tighter than recent-only |
| H1 | **watchdog**: over the last 100 attempts, the *net* applied correction (vector sum in the odom frame) > 0.1 m or 1° (below window × clamp = 0.2 m / 2°, so it can fire), or gate failures ≥ 30 % (≥ 20 attempts) | flush all submaps, recent map only, no use or insert for 10 s, then rebuild from clean scans |
| H2 | **scene change**: long overlap ratio < 50 % of its running median, or > 20 % of the last carving's rays crossed usable voxels | suspend use and insertion |
| H3 | **chain break / INIT / LOST** | flush |

Hard rules: no IMU term anywhere in this path (the motion prior uses STRIDE's own outputs); the
LoFactor message is unchanged (long-map decisions go to diagnostics and `lo_replay --scan-log`);
with `enable: false` no long-map code runs and output is bit-identical (tested).

## 5. Changes against the first version of this page (found while implementing)
- **Association.** Recent-first was the plan. On the synthetic station it was never used
  (`no_overlap` on 2751 of 3015 scans): a revisited place enters the recent map with the first
  scan that sees it, so the long map only ever covers newly revealed geometry. The drift gain of
  plain `map.ttl 300` comes from matching old (frozen) voxels, so the default is `long_first`; the
  gate still compares every result with the recent-only T_r.
- **Watchdog** on the net (vector) correction: summing magnitudes flushed 5 times on the drift-free
  synthetic station (mm-level jitter adds up).
- **Gain 0.05, clamp 2 mm / 0.02°** (first 0.25, 5 mm / 0.05°): on GrandTour the per-scan disagreement
  between the tiers is ≈ 5 mm / 0.04° (p50) of registration noise, against ≈ 0.1 mm/scan of real drift.
  A large gain feeds that noise into the pose and, through S8, into the recent map; the result was
  more REJECT/LOST on the marginal stretches (SBB-1 station, ETH-1). Tuning log: LIO_REPORT §7.
- **`drift_weight`** (new): D1 as independent per-voxel variance hides a rigid drift from the long
  registration (old voxels hardly pull). Lower values gave the long map more pull and more drift
  removal on the tuning set, but also false accepts and a lost track (LIO_REPORT §7); default stays 1.
- **Blacklisting on disagreement**: a rigidly shifted submap that dominates the match is
  self-consistent, so its residuals look fine; only the comparison with T_r (no convergence,
  motion prior, χ²) can see it.

## 6. Cost
One extra NN pass (overlap, 4000 points) + ≤ 8 GN iterations on ≤ 4000 points + 512 DDA rays per
scan. Measured per-scan p50/p99 and peak RSS: LIO_REPORT §7.
