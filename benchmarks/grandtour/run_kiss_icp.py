#!/usr/bin/env python3
"""Run KISS-ICP (pure LiDAR odometry) on a converted GrandTour bag; write TUM poses of the LiDAR frame.

    PYTHONPATH=<kiss-icp install> python3 run_kiss_icp.py BAG OUT.tum [--max-range 100] [--min-range 0]

Reads /livox/lidar (livox_ros_driver2/CustomMsg, sqlite3 bag from grandtour_convert.py) directly,
gives KISS-ICP the per-point times for its own deskew (normalised to [0, 1] over the scan), and
stamps each pose at mid-scan (KISS-ICP deskews to the middle of the scan). Map the poses to the
base frame with `to_tum.py BAG OUT.tum kiss_icp.tum --body-frame livox_lidar`.
Configuration: KISS-ICP's own defaults (KISSConfig()), only the range limits are arguments; the
values used are printed and belong next to the results (README fairness rules).
"""
import argparse
import sqlite3
import struct
import sys
import time
from pathlib import Path

import numpy as np

CP = np.dtype({'names': ['offset_time', 'x', 'y', 'z'], 'formats': ['<u4', '<f4', '<f4', '<f4'],
               'offsets': [0, 4, 8, 12], 'itemsize': 20})


def scans(bag):
    db = sqlite3.connect(str(next(Path(bag).glob('*.db3'))))
    tid = db.execute("select id from topics where name='/livox/lidar'").fetchone()[0]
    for (data,) in db.execute('select data from messages where topic_id=? order by timestamp', (tid,)):
        b = bytes(data)
        flen = struct.unpack_from('<I', b, 12)[0]
        p = 16 + flen
        p += (-(p - 4)) % 8
        t0, n = struct.unpack_from('<QI', b, p)
        p += 20
        a = np.frombuffer((b[p:] + b'\0')[:n * 20], dtype=CP)
        yield t0, np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64), a['offset_time'].astype(np.float64)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--max-range', type=float, default=None)
    ap.add_argument('--min-range', type=float, default=None)
    ap.add_argument('--timing', default=None, help='per-scan time [ms] CSV')
    a = ap.parse_args()
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    cfg = KISSConfig()
    if a.max_range is not None:
        cfg.data.max_range = a.max_range
    if a.min_range is not None:
        cfg.data.min_range = a.min_range
    if cfg.mapping.voxel_size is None:          # KISS-ICP's own rule (pipeline.py)
        cfg.mapping.voxel_size = float(cfg.data.max_range / 100.0)
    print(f'kiss-icp config: max_range {cfg.data.max_range} min_range {cfg.data.min_range} '
          f'voxel {cfg.mapping.voxel_size} deskew {cfg.data.deskew}', flush=True)
    odom = KissICP(cfg)
    out, times = [], []
    for t0, pts, off in scans(a.bag):
        span = max(off.max(), 1.0)
        w = time.perf_counter()
        odom.register_frame(pts, off / span)
        times.append((time.perf_counter() - w) * 1000)
        out.append((t0 + int(span / 2), odom.last_pose.copy()))
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/lo_tools/scripts'))
    from trajmath import Trajectory, write_tum
    write_tum(a.out, Trajectory([t for t, _ in out], [T for _, T in out]))
    if a.timing:
        np.savetxt(a.timing, np.array(times), fmt='%.3f')
    print(f'{len(out)} poses -> {a.out}; time/scan median {np.median(times):.1f} ms p99 {np.percentile(times, 99):.1f} ms')


if __name__ == '__main__':
    main()
