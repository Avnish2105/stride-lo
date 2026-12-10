#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Run KISS-ICP on a PointCloud2 topic of a ROS 2 bag; write TUM poses of the base frame.

  run_kiss_icp.py BAG TOPIC OUT.tum --base-T-lidar x y z qx qy qz qw [--timing ms.csv]
                  [--time-field time] [--max-range M] [--min-range M]

Needs `kiss-icp` and `rosbags` (pip). No ROS needed. Per-point times (relative or absolute, any
float/integer field named by --time-field) are normalised to [0, 1] over the scan for KISS-ICP's
own deskew; the pose is stamped at mid-scan (where KISS-ICP deskews to). Configuration:
KISS-ICP's defaults (KISSConfig()); only the range limits are arguments, printed with the run.
Base frame pose: T_world_base = T_world_lidar * inverse(T_base_lidar).
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore

NP = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def pose(v):
    x, y, z, qx, qy, qz, qw = v
    q = np.array([qw, qx, qy, qz]) / np.linalg.norm([qw, qx, qy, qz])
    w, a, b, c = q
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (b * b + c * c), 2 * (a * b - c * w), 2 * (a * c + b * w)],
                 [2 * (a * b + c * w), 1 - 2 * (a * a + c * c), 2 * (b * c - a * w)],
                 [2 * (a * c - b * w), 2 * (b * c + a * w), 1 - 2 * (a * a + b * b)]]
    T[:3, 3] = [x, y, z]
    return T


def scans(bag, topic, time_field):
    ts = get_typestore(Stores.ROS2_JAZZY)
    with Reader(bag) as r:
        conns = [c for c in r.connections if c.topic == topic]
        if not conns:
            sys.exit(f'{topic} not in {bag}')
        for conn, _, raw in r.messages(connections=conns):
            m = ts.deserialize_cdr(raw, conn.msgtype)
            dt = np.dtype({'names': [f.name for f in m.fields],
                           'formats': [('>' if m.is_bigendian else '<') + NP[f.datatype] for f in m.fields],
                           'offsets': [f.offset for f in m.fields], 'itemsize': m.point_step})
            p = np.frombuffer(bytes(m.data), dtype=dt, count=m.width * m.height)
            xyz = np.stack([p['x'], p['y'], p['z']], 1).astype(np.float64)
            ok = np.isfinite(xyz).all(1) & (np.abs(xyz).sum(1) > 0)
            t = p[time_field].astype(np.float64)[ok]
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t.size and abs(t.min() - stamp) > 1e3:     # relative times: make them absolute
                t = t + stamp
            yield xyz[ok], t


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('topic')
    ap.add_argument('out')
    ap.add_argument('--base-T-lidar', type=float, nargs=7, required=True)
    ap.add_argument('--time-field', default='time')
    ap.add_argument('--max-range', type=float, default=None)
    ap.add_argument('--min-range', type=float, default=None)
    ap.add_argument('--timing', default=None, help='per-scan time [ms], one per line')
    a = ap.parse_args()
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    cfg = KISSConfig()
    if a.max_range is not None:
        cfg.data.max_range = a.max_range
    if a.min_range is not None:
        cfg.data.min_range = a.min_range
    if cfg.mapping.voxel_size is None:          # KISS-ICP's own rule (its pipeline.py)
        cfg.mapping.voxel_size = float(cfg.data.max_range / 100.0)
    print(f'kiss-icp config: max_range {cfg.data.max_range} min_range {cfg.data.min_range} '
          f'voxel {cfg.mapping.voxel_size} deskew {cfg.data.deskew}', flush=True)
    lidar_T_base = np.linalg.inv(pose(a.base_T_lidar))
    odom = KissICP(cfg)
    rows, times = [], []
    for xyz, t in scans(a.bag, a.topic, a.time_field):
        t0, t1 = t.min(), t.max()
        w = time.perf_counter()
        odom.register_frame(xyz, (t - t0) / max(t1 - t0, 1e-9))
        times.append((time.perf_counter() - w) * 1000)
        T = odom.last_pose @ lidar_T_base
        rows.append((0.5 * (t0 + t1), T))
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/stride_tools/scripts'))
    from trajmath import Trajectory, write_tum   # stamps in ns, 4x4 poses
    write_tum(a.out, Trajectory([int(round(tm * 1e9)) for tm, _ in rows], [T for _, T in rows]))
    if a.timing:
        np.savetxt(a.timing, np.array(times), fmt='%.3f')
    print(f'{len(rows)} poses -> {a.out}; time/scan median {np.median(times):.1f} ms '
          f'p99 {np.percentile(times, 99):.1f} ms')


if __name__ == '__main__':
    main()
