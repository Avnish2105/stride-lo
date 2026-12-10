#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Copy a PointCloud2 topic keeping every N-th point (in order), plus other topics unchanged.

  decimate_cloud.py IN_BAG OUT_BAG TOPIC N [--keep TOPIC ...]

For FAST-LIO2, whose `point_filter_num: N` keeps exactly the points with index % N == 0: feeding it
this copy with `point_filter_num: 1` gives the estimator the same points, in N-times smaller
messages. Large best-effort clouds are otherwise dropped in DDS transport during `ros2 bag play`
(Hilti 2022, 1.2 MB scans: up to 60 % lost), which would score transport, not the method.
"""
import argparse
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader, Writer
from rosbags.typesys import Stores, get_typestore


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('inp')
    ap.add_argument('out')
    ap.add_argument('topic')
    ap.add_argument('n', type=int)
    ap.add_argument('--keep', nargs='*', default=[])
    a = ap.parse_args()
    ts = get_typestore(Stores.ROS2_JAZZY)
    if Path(a.out).exists():
        raise SystemExit(f'{a.out} exists')
    n_in = n_out = 0
    with Reader(a.inp) as r, Writer(a.out, version=8) as w:
        conns = [c for c in r.connections if c.topic in [a.topic] + a.keep]
        out = {c.id: w.add_connection(c.topic, c.msgtype, typestore=ts) for c in conns}
        for c, t, raw in r.messages(connections=conns):
            if c.topic == a.topic:
                m = ts.deserialize_cdr(raw, c.msgtype)
                pts = np.frombuffer(m.data, dtype=np.uint8).reshape(-1, m.point_step)[::a.n]
                m.data = np.ascontiguousarray(pts).ravel()
                m.height, m.width, m.row_step = 1, pts.shape[0], pts.shape[0] * m.point_step
                m.is_dense = False
                raw = ts.serialize_cdr(m, c.msgtype)
                n_in += 1
            w.write(out[c.id], t, raw)
            n_out += 1
    print(f'{n_in} clouds decimated 1/{a.n}, {n_out} messages written to {a.out}')


if __name__ == '__main__':
    main()
