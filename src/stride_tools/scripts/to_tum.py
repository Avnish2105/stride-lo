#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Export a pose topic from a ROS 2 bag as a TUM trajectory of the base frame.

  ros2 run stride_tools to_tum.py BAG TOPIC OUT.tum [--body-frame FRAME --base-frame base]

TOPIC may be nav_msgs/Odometry, geometry_msgs/PoseStamped or PoseWithCovarianceStamped. When the
topic's pose is of another body frame (FAST-LIO "body", KISS-ICP "lidar", a GT prism), give
--body-frame: poses are mapped to the base frame with T_body_base from /tf_static
(T_world_base = T_world_body * T_body_base). Writes `t x y z qx qy qz qw`.
TOPIC may also be a TUM file (e.g. KISS-ICP's poses of the LiDAR frame): the bag then only
supplies /tf_static for --body-frame.

--factors: TOPIC is STRIDE's stride_msgs/LoFactor topic. The factors are chained into poses (base
frame): a factor whose i is the previous factor's j, in the same chain, continues the segment;
anything else (chain break, a gap with no factor) starts a new one. The output has a 9th column,
the segment id (trajmath.read_segmented_tum). This scores STRIDE on what it emits, never on the
debug odometry's carry-over through gaps.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import evaluate as ev  # noqa: E402  (needs a sourced ROS 2 environment)
from trajmath import Trajectory, inv, read_tum, write_segmented_tum, write_tum  # noqa: E402


def pose_of(m):
    p = getattr(m, 'pose', None)
    return p.pose if hasattr(p, 'pose') else p  # Odometry/PoseWithCov: .pose.pose; PoseStamped: .pose


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('topic')
    ap.add_argument('out')
    ap.add_argument('--body-frame', default=None)
    ap.add_argument('--base-frame', default='base')
    ap.add_argument('--factors', action='store_true', help='TOPIC is a LoFactor topic: chain into segments')
    a = ap.parse_args()
    if a.factors:
        data, types = ev.read_bag(a.bag, [a.topic])
        segs, cur, last = [], None, None
        for f in data[a.topic]:
            ti, tj = ev.stamp_ns(f.stamp_i), ev.stamp_ns(f.stamp_j)
            if cur is None or last is None or ti != last[0] or f.chain_id != last[1]:
                if cur and len(cur[0]) > 1:
                    segs.append(Trajectory(*cur))
                cur = ([ti], [np.eye(4)])
            cur[0].append(tj)
            cur[1].append(cur[1][-1] @ ev.pose_to_T(f.t_ij))
            last = (tj, f.chain_id)
        if cur and len(cur[0]) > 1:
            segs.append(Trajectory(*cur))
        write_segmented_tum(a.out, segs)
        print(f'{a.topic}: {len(data[a.topic])} factors -> {len(segs)} segments -> {a.out}')
        return 0
    from_file = os.path.isfile(a.topic)
    data, types = ev.read_bag(a.bag, ['/tf_static'] if from_file else [a.topic, '/tf_static'])
    if not from_file and a.topic not in types:
        sys.exit(f'{a.topic} not in {a.bag}')
    T_body_base = None
    if a.body_frame and a.body_frame != a.base_frame:
        T_base_body = ev.static_transform(data['/tf_static'], a.base_frame, a.body_frame)
        if T_base_body is None:
            sys.exit(f'no /tf_static chain {a.base_frame} -> {a.body_frame}')
        T_body_base = inv(T_base_body)
    if from_file:
        src = read_tum(a.topic)
        stamps, poses = list(src.t), list(src.T)
    else:
        stamps = [ev.stamp_ns(m.header.stamp) for m in data[a.topic]]
        poses = [ev.pose_to_T(pose_of(m)) for m in data[a.topic]]
    if T_body_base is not None:
        poses = [T @ T_body_base for T in poses]
    traj = Trajectory(stamps, poses)
    write_tum(a.out, traj)
    print(f'{a.topic}: {len(traj)} poses -> {a.out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
