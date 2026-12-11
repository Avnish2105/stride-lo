# Known limitations

What STRIDE does not do well yet, measured on the benchmarks in [benchmarks.md](benchmarks.md).
Each item says what happens, why, and what to do about it. If you hit one that is not listed,
please open an issue with a bag snippet, your config and `/diagnostics`.

## Not validated yet

- **No live field run.** STRIDE has run on recorded real data (GrandTour, Hilti 2022, RTK-SLAM)
  and in simulation, never live on a robot in the field.
- **Jetson Orin timing on real scans is not measured.** See [Compute budget](#compute-budget-and-jetson-orin).
- **Ouster and Velodyne presets** are checked only by unit tests and the synthetic
  spinning-LiDAR fault suite. The Hesai XT32 preset has been run on recorded data only.
  Reports from anyone with the hardware are welcome ([INTEGRATION.md](INTEGRATION.md) section 2.1).
- **PTP drift** is checked only when a PTP monitor publishes the offset (`topics.ptp_offset`).

## Integrity

- **One known false accept on Hilti Exp18.** At 309.4 s a factor's roll is off by 1.1°
  (confirmed by the gyro), during a 29°/s turn, while its Σ claims less. It is 1 of 1324
  factors, and the only one on all real data after GT-anchored scoring (GrandTour 31 missions:
  0; Exp14: 0). Handheld spinning LiDAR at high rotation rates is the regime closest to the
  edge; a backend with a robust kernel (Huber/Cauchy) on the factors absorbs a single outlier
  like this.
- **Σ is conservative on most data** (GrandTour preset, recalibrated in I73: mean NEES 1.33,
  median over missions 1.21; 6 would be exact). A graph therefore under-weights STRIDE
  slightly. The limit is a heavy tail of real 0.1 s errors (single factors 28–36 mm off):
  with every factor's NEES held under the false-accept threshold, a mean of about 2.4 is the
  most this data allows. Under-confident is safe, over-confident is not. Other robots: refit
  on your own ground-truth bag ([TUNING.md](TUNING.md#recalibrating-the-covariance-from-a-bag)).

## Availability

- **LOSTs.** With the default config, GrandTour has 5 LOSTs over 31 missions (ARC-3: 2; ETH-3,
  LEICA-2, SBB-1: 1 each), and Hilti Exp18 has 3. Checked against GT, two of them are correct
  rejections (SBB-1, ARC-3 at 151.8 s), and 2 of the 5 break the chain (ARC-3, LEICA-2). In the
  other three (ARC-3 at 529 s, ETH-3, LEICA-2),
  STRIDE rejects registrations that were right: when the robot enters a new area, the share of
  points matching the map, or the fit residual, crosses its limit (`integrity.inlier_min`,
  `integrity.residual_ratio_max`). These limits also catch real mismatches, so they stay as they
  are. A LOST is 5 rejected
  scans in a row. STRIDE then tries to match against its kept map for 2 s; if that fails, it
  restarts the map with a new `chain_id`. No factors come out in that window, and recovery is
  automatic ([ARCHITECTURE.md](ARCHITECTURE.md), health state machine).
- **Raw chained trajectories break at a chain restart.** After a restart a new factor chain starts, and
  chaining factors alone cannot connect the chains. This is why STRIDE's whole-trajectory ATE
  on Exp18 is 6.6 m (FAST-LIO2: 0.22 m) even though its 0.1 s error is lower. In a graph with
  any other odometry source (legs, wheel, VIO, IMU preintegration) the gaps are bridged, which
  is the intended use. STRIDE is a factor source, not a complete odometry system.
- **Sky at the end of a Mid-360 scan (handheld, outdoors).** The clock-health check reads the
  scan end from the last *valid* point. When the sensor tilts toward open sky, the last returns
  are missing, the apparent scan end moves by about 18 ms, and the check rejects scans for
  seconds at a time (RTK-SLAM Stadtgarten sequences). Missing factors, not wrong ones. On a
  robot whose LiDAR always sees ground this does not happen.

## Accuracy

- **Long featureless stretches and degenerate platforms.** On KAEB-1, KAEB-3, HEAP-1 and
  SBB-1/2 FAST-LIO2 is clearly better: a small along-track scale bias in long featureless
  stretches, and a slide on a degenerate platform. Σ covers the doubt (no false accepts), but
  the drift is real. FAST-LIO2 fuses the accelerometer there; STRIDE by design does not
  (the IMU never enters the factor).
- **Without an IMU** (`lidar_only`), deskew and the seed use constant velocity. Expect lower
  availability under fast rotation; Σ is widened to cover it ([INTEGRATION.md](INTEGRATION.md) section 2.2).

## Compute budget and Jetson Orin

STRIDE's budget is a median of 25 ms and a p99 of 50 ms per scan on 2 cores of a Jetson AGX
Orin (MAXN, `orin_setup.sh`, 2 pinned cores). The Orin has been timed on synthetic and
simulated scans only:
- the synthetic scenarios: worst median 13.6 ms, worst p99 17.2 ms;
- `lo_replay` of simulated Mid-360 bags: p99 11–14 ms;
- the live node: p99 11.7 ms.

That was 1.4–1.7× the time of the same runs on an x86 laptop. Those runs predate the 1 km
persistent map. On real GrandTour missions with today's defaults, the laptop's whole-run
median is 11–16 ms and its p99 30–45 ms on the large missions. The spread is from run to run of
the same bag and config, with machine load. Scaled by 1.4–1.7×, that is about 45–75 ms on an
Orin. **The p99 budget is likely exceeded on large real missions.** This is a projection, not a
measurement.

The compute preset `jetson_orin` (`compute:=jetson_orin`, or `lo_replay --compute
jetson_orin`) turns the 1 km persistent map off and uses the 30 s map. Measured on KAEB-1,
SBB-1 and ARC-2 (laptop, defaults run twice):

| | Defaults | `jetson_orin` |
|---|---|---|
| Peak memory (RSS) | 597 MB | 256 MB |
| Whole-run p99 per scan, KAEB-1 / SBB-1 / ARC-2 | 30–45 / 29–38 / 11–20 ms | 31 / 39 / 16 ms |
| ATE KAEB-1 / SBB-1 | 0.181 / 0.336 m | 0.191 / 0.366 m |
| False accepts, LOSTs, NEES | – | unchanged |

The preset saves memory, not measurable time: its p99 is inside the run-to-run spread of the
defaults. If an Orin misses the time budget (or the laptop numbers above already worry you), the levers are the registration point budget
(`limits.max_registration_points`, `voxel.*`) and the GICP iterations (`gicp.*`). Each one
costs accuracy and needs a before/after replay ([TUNING.md](TUNING.md)). Start with the
defaults, check `/diagnostics` timing on the robot (after `src/stride_ros/scripts/orin_setup.sh`),
and use the preset when memory is tight.
