# Benchmarks

Reproducible comparisons of STRIDE with FAST-LIO2 and KISS-ICP on public datasets. The results
and how to read them are in [docs/benchmarks.md](../docs/benchmarks.md).

| directory | what |
|---|---|
| [`hilti2022/`](hilti2022/) | Hilti SLAM Challenge 2022, handheld Hesai XT32: download, convert, run all three, table |
| [`common/`](common/) | method runners shared by the datasets |

Every dataset directory follows the same pattern:
1. `download.sh` fetches and converts the data into a local `DATA_DIR`. No dataset content is
   stored in this repository.
2. `run.sh` runs each method, one after another.
3. `benchmark.py` writes `DATA_DIR/bench/BENCH.md`.

`benchmark.py` lives in [`src/stride_tools/scripts`](../src/stride_tools/scripts/benchmark.py) and
needs no ROS. Adding a method means dropping its `<method>.tum` (base frame, TUM format) next to
`gt.tum`.

## Common runners

- [`common/run_fast_lio.sh`](common/run_fast_lio.sh) plays a bag into FAST-LIO2 and records
  `/Odometry` as TUM.
- [`common/decimate_cloud.py`](common/decimate_cloud.py) pre-applies FAST-LIO2's
  `point_filter_num`, keeping the same points in smaller messages so that DDS does not drop
  scans.
- [`common/run_kiss_icp.py`](common/run_kiss_icp.py) runs KISS-ICP (Python package) directly on a
  bag's PointCloud2 topic, without ROS.

## FAST-LIO2 setup

The benchmarks use the ROS 2 port [Ericsii/FAST_LIO](https://github.com/Ericsii/FAST_LIO), built in
its own workspace, `data/baselines/ws` by default (override with `FAST_LIO_WS`):

```bash
mkdir -p data/baselines/ws/src && cd data/baselines/ws/src
git clone --recursive https://github.com/Ericsii/FAST_LIO.git
cd .. && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

The build needs `livox_ros_driver2` on the path, as FAST-LIO2 requires. The dataset scripts skip
FAST-LIO2 when the workspace is missing.

## Fairness rules

- Each method runs with its published configuration. Only sensor facts are changed (topics,
  extrinsics, ring count, time units), and every change is marked in the config file.
- All methods get the same input data and the same extrinsics. STRIDE's IMU use is restricted by
  design (gyro for deskew and seed only); the others use the IMU as they normally do.
- Methods run one at a time on one machine, and timings are reported with the hardware.
- STRIDE's numbers come from `lo_replay`, which runs the node's pipeline on bag time. The output is
  deterministic: the same bag gives the same output hash.
