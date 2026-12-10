# Hilti SLAM Challenge 2022 (handheld Hesai XT32)

Two sequences of the [Hilti SLAM Challenge 2022](https://hilti-challenge.com/dataset-2022.html):
a handheld rig with a Hesai PandarXT-32 (10 Hz, 32 rings) and an Alphasense IMU (Bosch BMI085,
400 Hz), with 6-DoF ground truth.

| sequence | scene | duration | path |
|---|---|---|---|
| `exp14` (exp14_basement_2) | basement rooms | 74 s | 38 m |
| `exp18` (exp18_corridor_lower_gallery_2) | corridor and lower gallery | 109 s | 51 m |

The data is licensed CC BY-NC-SA 3.0. These scripts download and convert it locally; nothing
derived from it is redistributed here.

## Run

```bash
benchmarks/hilti2022/download.sh data/hilti            # ~15 GB download, ~8 GB kept after conversion
benchmarks/hilti2022/run.sh data/hilti exp14 exp18     # STRIDE, FAST-LIO2, KISS-ICP, then the table
```

`run.sh` writes `data/hilti/bench/BENCH.md` (`benchmark.py`), plus per sequence
`stride.eval.txt`/`stride.extra.json` (factor NEES, false accepts) and each method's log. Methods
run one after another. Needs `pip install rosbags kiss-icp` and FAST-LIO2 built as in
[../README.md](../README.md).

## Configurations

- **STRIDE**: the `hesai_xt32` sensor preset plus [`stride.yaml`](stride.yaml), which holds only rig
  facts (topics, frames, extrinsics, a self-filter box). Replay with `--arrival stamp`, because
  the bags are stamped at scan start.
- **FAST-LIO2**: the ROS 2 port's published `config/velodyne.yaml` with only sensor facts changed;
  see [`fast_lio.yaml`](fast_lio.yaml), where each change is marked `# hilti`.
  - Its `point_filter_num: 4` is applied before playback by `decimate_cloud.py`, so FAST-LIO2
    receives exactly the same points as with the original setting.
  - The reason is transport: with full 1.2 MB scans, `ros2 bag play` lost up to 60 % of them in
    DDS.
- **KISS-ICP**: its defaults (`KISSConfig()`, deskew on, voxel = max range / 100 = 1 m), LiDAR
  only, with the same 0.5 m minimum range as the others.
  - A shorter indoor range (30 m, 0.3 m voxels) halves its Exp14 ATE (2.5 → 1.3 m).
  - The table keeps the defaults.

All three methods get the same LiDAR-in-IMU extrinsic from the dataset's
`lidar_calibration.yaml`. Its quaternion is in (x y z w) order; the gyro check rejects the
(w x y z) reading.

## Scoring STRIDE's covariance here

The ground truth is 10 Hz. Factors sit 25–50 ms off its stamps, and during 60°/s handheld turns,
interpolating it is off by up to 1.6° per 0.1 s. There the raw gyro agrees with STRIDE to 0.2°.
That interpolation error is larger than a factor's own error, so plain `evaluate.py` over-counts
rotation false accepts.

`evaluate.py --gyro-bag` adds a second score. It takes the ground truth at its own stamps nearest
each factor's ends and bridges the remaining few milliseconds with the gyro
(`trajmath.anchored_rotation`). Both scores are reported. The gyro also seeds STRIDE's rotation,
which is why the bridge is kept to the gaps.
