#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Hilti SLAM Challenge 2022 ROS 1 bag -> ROS 2 bag for the benchmark (LiDAR + IMU only).

  convert.py IN.bag OUT_DIR [--gt GT.txt]

Needs `rosbags` (pip install rosbags); no ROS 1 installation. Writes:
  OUT_DIR/bag/               ROS 2 bag (sqlite3) with
     /hesai/pandar           the original PointCloud2 (Hesai layout: float64 absolute `timestamp`),
                             what STRIDE's hesai_xt32 preset reads
     /velodyne_points        the same points in the Velodyne layout (float32 `time`, seconds since
                             the header stamp = first point; uint16 `ring`), for FAST-LIO2
     /imu                    sensor_msgs/Imu as recorded
     /ground_truth/odom      nav_msgs/Odometry of the IMU frame (with --gt), for evaluate.py
  OUT_DIR/gt.tum             ground truth (the IMU frame = the benchmark's base frame), TUM
Camera images are dropped. The dataset is CC BY-NC-SA 3.0 (hilti-challenge.com): do not
redistribute the converted bag outside those terms.
"""
import argparse
import shutil
import sys
from pathlib import Path

import numpy as np
from rosbags.rosbag1 import Reader as Reader1
from rosbags.rosbag2 import Writer as Writer2
from rosbags.typesys import Stores, get_typestore

PC2 = 'sensor_msgs/msg/PointCloud2'
ODOM = 'nav_msgs/msg/Odometry'
IMU = 'sensor_msgs/msg/Imu'
# PointField datatypes
F32, F64, U16 = 7, 8, 4
NP = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_dtype(msg):
    names, formats, offsets = [], [], []
    for f in msg.fields:
        names.append(f.name)
        formats.append(('>' if msg.is_bigendian else '<') + NP[f.datatype])
        offsets.append(f.offset)
    return np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                     'itemsize': msg.point_step})


def to_velodyne(msg, ts2):
    """Velodyne-layout copy (x y z intensity time ring), time relative to the first point."""
    pts = np.frombuffer(bytes(msg.data), dtype=cloud_dtype(msg), count=msg.width * msg.height)
    t = pts['timestamp'].astype(np.float64)
    ok = np.isfinite(pts['x']) & np.isfinite(pts['y']) & np.isfinite(pts['z'])
    pts, t = pts[ok], t[ok]
    t0 = float(t.min()) if t.size else 0.0
    out = np.zeros(pts.size, dtype=np.dtype({
        'names': ['x', 'y', 'z', 'intensity', 'time', 'ring'],
        'formats': ['<f4', '<f4', '<f4', '<f4', '<f4', '<u2'],
        'offsets': [0, 4, 8, 12, 16, 20], 'itemsize': 24}))
    for k in ('x', 'y', 'z'):
        out[k] = pts[k]
    out['intensity'] = pts['intensity'] if 'intensity' in pts.dtype.names else 0.0
    out['time'] = (t - t0).astype(np.float32)
    out['ring'] = pts['ring'] if 'ring' in pts.dtype.names else 0
    PF = ts2.types['sensor_msgs/msg/PointField']
    Hdr = ts2.types['std_msgs/msg/Header']
    Time = ts2.types['builtin_interfaces/msg/Time']
    sec = int(t0)
    stamp = Time(sec=sec, nanosec=int(round((t0 - sec) * 1e9)) % 1000000000)
    fields = [PF(name=n, offset=o, datatype=d, count=1) for n, o, d in
              (('x', 0, F32), ('y', 4, F32), ('z', 8, F32), ('intensity', 12, F32),
               ('time', 16, F32), ('ring', 20, U16))]
    return ts2.types[PC2](header=Hdr(stamp=stamp, frame_id=msg.header.frame_id), height=1,
                          width=out.size, fields=fields, is_bigendian=False, point_step=24,
                          row_step=24 * out.size, data=np.frombuffer(out.tobytes(), np.uint8),
                          is_dense=True), int(t0 * 1e9)


def read_gt(path):
    return [l.split() for l in open(path) if l.strip() and not l.startswith('#')]


def gt_messages(rows, ts2):
    """TUM rows (t x y z qx qy qz qw, IMU frame) -> (t_ns, nav_msgs/Odometry) in a world frame."""
    T = ts2.types
    for r in rows:
        t = float(r[0])
        sec = int(t)
        ns = int(round((t - sec) * 1e9))
        if ns >= 1000000000:
            sec, ns = sec + 1, ns - 1000000000
        x, y, z, qx, qy, qz, qw = (float(v) for v in r[1:8])
        pose = T['geometry_msgs/msg/PoseWithCovariance'](
            pose=T['geometry_msgs/msg/Pose'](position=T['geometry_msgs/msg/Point'](x=x, y=y, z=z),
                                             orientation=T['geometry_msgs/msg/Quaternion'](x=qx, y=qy, z=qz, w=qw)),
            covariance=np.zeros(36))
        twist = T['geometry_msgs/msg/TwistWithCovariance'](
            twist=T['geometry_msgs/msg/Twist'](linear=T['geometry_msgs/msg/Vector3'](x=0, y=0, z=0),
                                               angular=T['geometry_msgs/msg/Vector3'](x=0, y=0, z=0)),
            covariance=np.zeros(36))
        hdr = T['std_msgs/msg/Header'](stamp=T['builtin_interfaces/msg/Time'](sec=sec, nanosec=ns), frame_id='world')
        yield sec * 1000000000 + ns, T[ODOM](header=hdr, child_frame_id='imu', pose=pose, twist=twist)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--gt', help='ground truth txt (TUM, IMU frame)')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    if (out / 'bag').exists():
        shutil.rmtree(out / 'bag')
    ts1 = get_typestore(Stores.ROS1_NOETIC)
    ts2 = get_typestore(Stores.ROS2_JAZZY)
    with Reader1(a.bag) as r:
        lidar = [c for c in r.connections if c.msgtype == PC2]
        imu = [c for c in r.connections if c.msgtype == IMU]
        print('topics:', sorted({c.topic + ' ' + c.msgtype for c in r.connections}))
        if len(lidar) != 1 or len(imu) < 1:
            sys.exit(f'expected one PointCloud2 and an Imu topic, got {len(lidar)} / {len(imu)}')
        imu = imu[:1]
        with Writer2(out / 'bag', version=8) as w:
            c_h = w.add_connection('/hesai/pandar', PC2, typestore=ts2)
            c_v = w.add_connection('/velodyne_points', PC2, typestore=ts2)
            c_i = w.add_connection('/imu', IMU, typestore=ts2)
            n = {'lidar': 0, 'imu': 0}
            for conn, t, raw in r.messages(connections=lidar + imu):
                msg = ts1.deserialize_ros1(raw, conn.msgtype)
                if conn.msgtype == IMU:
                    w.write(c_i, t, ts2.serialize_cdr(msg, IMU))
                    n['imu'] += 1
                    continue
                if n['lidar'] == 0:
                    print('cloud fields:', [(f.name, f.datatype, f.offset) for f in msg.fields],
                          'point_step', msg.point_step, 'frame', msg.header.frame_id)
                w.write(c_h, t, ts2.serialize_cdr(msg, PC2))
                vel, _ = to_velodyne(msg, ts2)
                w.write(c_v, t, ts2.serialize_cdr(vel, PC2))
                n['lidar'] += 1
            if a.gt:
                rows = read_gt(a.gt)
                c_g = w.add_connection('/ground_truth/odom', ODOM, typestore=ts2)
                for t, msg in gt_messages(rows, ts2):
                    w.write(c_g, t, ts2.serialize_cdr(msg, ODOM))
    print(f"wrote {n['lidar']} clouds and {n['imu']} IMU samples to {out / 'bag'}")
    if a.gt:
        with open(out / 'gt.tum', 'w') as f:
            for row in rows:
                f.write(' '.join(row[:8]) + '\n')
        print(f'wrote {len(rows)} ground-truth poses to {out / "gt.tum"} and /ground_truth/odom')


if __name__ == '__main__':
    main()
