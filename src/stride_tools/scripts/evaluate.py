#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Evaluate a STRIDE output bag (lo_replay --out DIR, or a recording of /stride_lo/* plus GT).

  ros2 run stride_tools evaluate.py OUT_DIR [--gt /ground_truth/odom] [--segment 10]
                                [--fastlio /Odometry --fastlio-frame livox_frame_imu]
                                [--json metrics.json] [--plot plot.png] [--kappa 20]
                                [--gyro-bag INPUT_BAG [--gyro-topic /imu]]

Metrics (docs/DESIGN.md "Validation and acceptance criteria"):
  RPE translation % and rotation deg/m over SEGMENT-metre GT path segments (LO debug odometry,
  within one chain), factor NEES (6-DoF, GTSAM order, right perturbation, base frame), false
  accepts (NEES > 40), availability (requests answered), and a kappa suggestion (NEES ~ 6).
  --gyro-bag: also score each factor's rotation against GT at GT's own stamps bridged to the factor
  stamps with that bag's gyro (needs gyro frame = base frame = GT frame). For low-rate GT of fast
  motion (handheld 10 Hz GT), whose interpolation error exceeds a factor's own error.
"""
import argparse
import os
import glob
import json
import sys

import numpy as np

try:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ImportError as e:  # pragma: no cover
    sys.exit(f'evaluate.py needs a sourced ROS 2 environment: {e}')

FALSE_ACCEPT_NEES = 40.0


sys.path.insert(0, __file__.rsplit('/', 1)[0])
from trajmath import (  # noqa: E402,F401  (ROS-free math, shared with benchmark.py)
    Trajectory, anchored_rotation, inv, path_length, pose_to_T, quat_to_R, rpe, se3_log, so3_log)


def static_transform(tf_msgs, parent, child):
    """T_parent_child composed along the /tf_static tree (None if not connected)."""
    edges = {}
    for tfm in tf_msgs:
        for t in tfm.transforms:
            q, p = t.transform.rotation, t.transform.translation
            T = np.eye(4)
            T[:3, :3] = quat_to_R(q.x, q.y, q.z, q.w)
            T[:3, 3] = [p.x, p.y, p.z]
            edges[t.child_frame_id] = (t.header.frame_id, T)
    T = np.eye(4)
    frame = child
    while frame != parent:
        if frame not in edges:
            return None
        frame, T_up = edges[frame][0], edges[frame][1]
        T = T_up @ T
    return T


def stamp_ns(s):
    return s.sec * 1_000_000_000 + s.nanosec


def read_bag(path, topics):
    reader = rosbag2_py.SequentialReader()
    storage = 'sqlite3' if glob.glob(os.path.join(path, '*.db3')) else 'mcap'   # converted datasets: sqlite3
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        out[topic].append(deserialize_message(data, get_message(types[topic])))
    return out, types


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--gt', default='/ground_truth/odom')
    ap.add_argument('--factor', default='/stride_lo/factor')
    ap.add_argument('--odom', default='/stride_lo/odometry')
    ap.add_argument('--requests', default='/stride_lo/node_request')
    ap.add_argument('--fastlio', default='/Odometry')
    ap.add_argument('--fastlio-frame', default='livox_frame_imu', help='URDF frame FAST-LIO "body" is')
    ap.add_argument('--base-frame', default='base')
    ap.add_argument('--segment', type=float, default=10.0)
    ap.add_argument('--kappa', type=float, default=None, help='kappa used for this run (for the suggestion)')
    ap.add_argument('--json', default=None)
    ap.add_argument('--gyro-bag', default=None, help='input bag whose gyro bridges GT stamps to factor stamps')
    ap.add_argument('--gyro-topic', default='/imu')
    ap.add_argument('--plot', default=None)
    a = ap.parse_args()

    data, _ = read_bag(a.bag, [a.factor, a.odom, a.gt, a.requests, a.fastlio, '/tf_static'])
    gt = Trajectory([stamp_ns(m.header.stamp) for m in data[a.gt]], [pose_to_T(m.pose.pose) for m in data[a.gt]])
    lo = Trajectory([stamp_ns(m.header.stamp) for m in data[a.odom]], [pose_to_T(m.pose.pose) for m in data[a.odom]])
    if len(gt) < 2:
        sys.exit(f'no ground truth on {a.gt}')

    # chain timeline from the factors
    chains = sorted({(stamp_ns(f.stamp_j), f.chain_id) for f in data[a.factor]})
    chain_t = np.array([c[0] for c in chains], dtype=np.int64)
    chain_id = [c[1] for c in chains]

    def chain_of(t):
        if not chains:
            return 0
        i = int(np.searchsorted(chain_t, t, side='right')) - 1
        return chain_id[max(i, 0)]

    rpe_t, rpe_r, nseg, seg_t, seg_r = rpe(lo, gt, a.segment, chain_of)

    imu_t = imu_w = None
    if a.gyro_bag:
        imu = read_bag(a.gyro_bag, [a.gyro_topic])[0][a.gyro_topic]
        imu_t = np.array([stamp_ns(m.header.stamp) for m in imu], dtype=np.int64)
        imu_w = np.array([[m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for m in imu])
        order = np.argsort(imu_t)
        imu_t, imu_w = imu_t[order], imu_w[order]
    nees_anch, fa_anch, gaps = [], [], []
    nees, nees_t, nees_dir, healths, false_accepts, worst = [], [], [], [], [], []
    for f in data[a.factor]:
        ti, tj = stamp_ns(f.stamp_i), stamp_ns(f.stamp_j)
        Gi, Gj = gt.at(ti), gt.at(tj)
        if Gi is None or Gj is None:
            continue
        xi = se3_log(inv(inv(Gi) @ Gj) @ pose_to_T(f.t_ij))
        C = np.array(f.covariance).reshape(6, 6)
        try:
            n = float(xi @ np.linalg.solve(C, xi))
            nt = float(xi[3:] @ np.linalg.solve(C[3:, 3:], xi[3:]))
        except np.linalg.LinAlgError:
            n, nt = float('inf'), float('inf')
        nees.append(n)
        nees_t.append(nt)
        dg = np.diag(C)
        nees_dir.append(xi ** 2 / np.where(dg > 0, dg, np.inf))   # per direction [rx ry rz tx ty tz]
        healths.append(f.health)
        if imu_t is not None and len(imu_t) > 1:
            Rr, gap = anchored_rotation(gt, imu_t, imu_w, ti, tj)
            if Rr is not None:
                x = xi.copy()
                x[:3] = so3_log(Rr.T @ pose_to_T(f.t_ij)[:3, :3])
                try:
                    na = float(x @ np.linalg.solve(C, x))
                except np.linalg.LinAlgError:
                    na = float('inf')
                nees_anch.append(na)
                gaps.append(gap)
                if na > FALSE_ACCEPT_NEES:
                    fa_anch.append((ti * 1e-9, tj * 1e-9, na, f.health, f.flags))
        if n > FALSE_ACCEPT_NEES:
            false_accepts.append((ti * 1e-9, tj * 1e-9, n, f.health, f.flags))
        worst.append((n, tj * 1e-9))
    req = {stamp_ns(r.stamp) for r in data[a.requests]}
    answered = {stamp_ns(f.stamp_j) for f in data[a.factor]} & req
    avail = len(answered) / len(req) if req else float('nan')

    # FAST-LIO comparison (body = fastlio-frame, mapped to base through /tf_static)
    fl = None
    if data[a.fastlio]:
        T_base_body = static_transform(data['/tf_static'], a.base_frame, a.fastlio_frame)
        if T_base_body is None:
            print(f'FAST-LIO: no /tf_static chain {a.base_frame} -> {a.fastlio_frame}; skipped')
        else:
            T_body_base = inv(T_base_body)
            fl_traj = Trajectory([stamp_ns(m.header.stamp) for m in data[a.fastlio]],
                                 [pose_to_T(m.pose.pose) @ T_body_base for m in data[a.fastlio]])
            fl = rpe(fl_traj, gt, a.segment)

    nees_arr = np.array(nees) if nees else np.array([float('nan')])
    m = {
        'factors': len(data[a.factor]), 'factors_with_gt': len(nees),
        'rpe_trans_pct': rpe_t, 'rpe_rot_deg_per_m': rpe_r, 'rpe_segments': nseg,
        'rpe_trans_median_pct': float(np.median(seg_t)) if seg_t else float('nan'),
        'rpe_trans_p90_pct': float(np.percentile(seg_t, 90)) if seg_t else float('nan'),
        'rpe_trans_max_pct': float(np.max(seg_t)) if seg_t else float('nan'),
        'rpe_rot_median_deg_per_m': float(np.median(seg_r)) if seg_r else float('nan'),
        'path_length_m': float(path_length(gt)),
        'mean_nees': float(np.mean(nees_arr)), 'median_nees': float(np.median(nees_arr)),
        'mean_nees_ok_health': float(np.mean([n for n, h in zip(nees, healths) if h == 0])) if any(h == 0 for h in healths) else float('nan'),
        'mean_nees_trans3': float(np.mean(nees_t)) if nees_t else float('nan'),
        'false_accepts': len(false_accepts), 'availability': avail, 'requests': len(req),
        'health_counts': {int(h): healths.count(h) for h in set(healths)},
    }
    if nees_dir:
        # 1-D normalised squared error per direction (expected mean 1; chi2(1) p95 = 3.84). A direction
        # whose p95 is far above 3.84 is overconfident there even when the 6-D mean NEES looks fine.
        z = np.array(nees_dir)
        m['nees_dir_mean'] = [float(v) for v in np.mean(z, axis=0)]
        m['nees_dir_p95'] = [float(v) for v in np.percentile(z, 95, axis=0)]
    if fl:
        m['fastlio_rpe_trans_pct'], m['fastlio_rpe_rot_deg_per_m'] = fl[0], fl[1]
    if nees_anch:
        m['anchored_mean_nees'] = float(np.mean(nees_anch))
        m['anchored_median_nees'] = float(np.median(nees_anch))
        m['anchored_false_accepts'] = len(fa_anch)
        m['anchored_median_gap_s'] = float(np.median(gaps))
    if a.kappa and nees:
        m['kappa_suggested'] = a.kappa * m['mean_nees'] / 6.0

    print(f"factors {m['factors']} ({m['factors_with_gt']} with GT)  RPE {rpe_t:.3f} %  {rpe_r:.4f} deg/m "
          f"({nseg} x {a.segment:g} m; median {m['rpe_trans_median_pct']:.3f} %, p90 "
          f"{m['rpe_trans_p90_pct']:.3f} %, max {m['rpe_trans_max_pct']:.3f} %; path {m['path_length_m']:.0f} m)")
    print(f"NEES mean {m['mean_nees']:.2f} median {m['median_nees']:.2f} (OK-health mean "
          f"{m['mean_nees_ok_health']:.2f}, trans-3 mean {m['mean_nees_trans3']:.2f})  "
          f"false accepts {len(false_accepts)}  availability {avail:.3f} of {len(req)} requests")
    if fl:
        print(f"FAST-LIO RPE {fl[0]:.3f} %  {fl[1]:.4f} deg/m")
    if 'kappa_suggested' in m:
        print(f"kappa suggestion for mean NEES 6: {m['kappa_suggested']:.2f} (now {a.kappa:g})")
    if nees_anch:
        print(f"GT-anchored rotation (gyro over median {1000 * m['anchored_median_gap_s']:.0f} ms gaps): NEES mean "
              f"{m['anchored_mean_nees']:.2f} median {m['anchored_median_nees']:.2f}  false accepts {len(fa_anch)}")
        for fa in fa_anch[:10]:
            print(f"  ANCHORED FALSE ACCEPT t_i={fa[0]:.3f} t_j={fa[1]:.3f} NEES={fa[2]:.1f} health={fa[3]} flags=0x{fa[4]:x}")
    for fa in false_accepts[:10]:
        print(f"  FALSE ACCEPT t_i={fa[0]:.3f} t_j={fa[1]:.3f} NEES={fa[2]:.1f} health={fa[3]} flags=0x{fa[4]:x}")
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(m, f, indent=2)
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 5))
        G0 = gt.at(lo.t[0]) if len(lo) else None
        if G0 is not None and len(lo):
            align = G0 @ inv(lo.T[0])
            P = np.array([(align @ T)[:3, 3] for T in lo.T])
            ax[0].plot(P[:, 0], P[:, 1], label='STRIDE LO')
        Q = np.array([T[:3, 3] for T in gt.T])
        ax[0].plot(Q[:, 0], Q[:, 1], 'k--', label='ground truth')
        ax[0].axis('equal')
        ax[0].legend()
        ax[0].set_title(f'RPE {rpe_t:.2f} %  {rpe_r:.3f} deg/m')
        if worst:
            w = np.array(worst)
            ax[1].semilogy(w[:, 1], w[:, 0], '.', ms=2)
            ax[1].axhline(6, color='g', label='ideal 6')
            ax[1].axhline(FALSE_ACCEPT_NEES, color='r', label='false accept 40')
            ax[1].legend()
            ax[1].set_title(f'factor NEES (mean {m["mean_nees"]:.2f})')
        fig.tight_layout()
        fig.savefig(a.plot, dpi=120)
    return 0 if not false_accepts else 1


if __name__ == '__main__':
    sys.exit(main())
