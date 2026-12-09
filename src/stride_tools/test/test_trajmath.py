# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""trajmath: TUM round trip, ATE invariance to a rigid offset, RPE of a known drift, checkpoints."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from trajmath import (R_to_quat, Trajectory, ate, bridged, checkpoint_ate, coverage, interval_errors,  # noqa: E402
                      quat_to_R, read_segmented_tum, read_tum, rpe, write_segmented_tum, write_tum)


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def loop(n=400, scale=1.0):
    """A 0.1 s-spaced 2-D loop of radius 10 m (path ~63 m)."""
    stamps, poses = [], []
    for k in range(n):
        a = 2 * math.pi * k / n
        T = np.eye(4)
        T[:3, :3] = rotz(a + math.pi / 2)
        T[:3, 3] = [10 * scale * math.cos(a), 10 * scale * math.sin(a), 0.01 * k]
        stamps.append(1_700_000_000_000_000_000 + k * 100_000_000)
        poses.append(T)
    return Trajectory(stamps, poses)


def test_quat_round_trip():
    for a in (0.0, 0.3, math.pi - 1e-3, -2.0):
        R = rotz(a) @ np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
        assert np.allclose(quat_to_R(*R_to_quat(R)), R, atol=1e-9)


def test_tum_round_trip(tmp_path):
    gt = loop()
    p = tmp_path / 'x.tum'
    write_tum(str(p), gt)
    back = read_tum(str(p))
    assert len(back) == len(gt)
    assert (back.t == gt.t).all()
    assert max(np.abs(a - b).max() for a, b in zip(back.T, gt.T)) < 1e-5


def test_ate_ignores_rigid_offset():
    gt = loop()
    off = np.eye(4)
    off[:3, :3] = rotz(0.7)
    off[:3, 3] = [5.0, -3.0, 1.0]
    est = Trajectory(list(gt.t), [off @ T for T in gt.T])
    rmse, _, _, n, rot = ate(est, gt)
    assert n == len(gt) and rmse < 1e-9 and rot < 1e-6
    assert rpe(est, gt, 10.0)[0] < 1e-9
    assert abs(coverage(est, gt) - 1.0) < 1e-9


def test_rpe_sees_scale_drift():
    gt, est = loop(), loop(scale=1.01)
    t, _, n, _, _ = rpe(est, gt, 10.0)
    assert n > 0 and abs(t - 1.0) < 0.05   # 1 % scale error -> ~1 % RPE


def test_checkpoint_ate_rigid_offset_and_error():
    gt = loop()
    off = np.eye(4)
    off[:3, :3] = rotz(-1.1)
    off[:3, 3] = [500000.0, 5400000.0, 300.0]   # UTM-like magnitudes
    # checkpoints between est samples (interpolated), every 40 poses
    pts = [(int(gt.t[k]) + 50_000_000, (off @ gt.at(int(gt.t[k]) + 50_000_000))[:3, 3],
            'indoor' if k < 200 else 'outdoor') for k in range(0, 399, 40)]
    r = checkpoint_ate(gt, pts)
    assert r['n'] == len(pts) and r['rmse'] < 1e-6 and r['drift_pct'] < 1e-6
    assert set(r['per_env']) == {'indoor', 'outdoor'}
    # 0.1 m error on one of 10 checkpoints -> rmse ~ 0.1 * sqrt(1/10) * (1 - 1/10) after the fit
    t0, q0, env0 = pts[3]
    pts[3] = (t0, q0 + np.array([0.0, 0.0, 0.1]), env0)
    r = checkpoint_ate(gt, pts)
    assert 0.02 < r['rmse'] < 0.04 and r['max'] < 0.1
    # a checkpoint outside the estimate is skipped
    r = checkpoint_ate(gt, pts + [(int(gt.t[-1]) + 10**9, q0, 'outdoor')])
    assert r['n'] == len(pts) and r['n_total'] == len(pts) + 1


def test_checkpoint_segments_split_at_dropouts():
    gt = loop()
    # estimate: a 2 s dropout in the middle, and a 1 m jump across it
    keep = [k for k in range(len(gt)) if not 180 <= k < 200]
    est = Trajectory([gt.t[k] for k in keep],
                     [gt.T[k] if k < 200 else _shift(gt.T[k], 1.0) for k in keep])
    pts = [(int(gt.t[k]), gt.T[k][:3, 3], 'outdoor') for k in range(0, 399, 20) if not 180 <= k < 200]
    r = checkpoint_ate(est, pts, max_gap_ns=3_000_000_000)
    assert r['breaks'] == 1 and r['seg_count'] == 2 and r['seg_n'] == len(pts)
    assert r['rmse'] > 0.2 and r['seg_rmse'] < 1e-6


def _shift(T, dx):
    S = T.copy()
    S[0, 3] += dx
    return S


def test_tiers_gt_as_method_and_no_gap_needs_no_bridge():
    gt = loop()
    a = interval_errors([gt], gt, 100_000_000)
    assert a['coverage'] > 0.99 and a['trans_rms_m'] < 1e-9 and a['wrong_rate'] == 0
    traj, share = bridged([gt], gt, gt)
    assert share == 0.0
    assert ate(traj, gt)[0] < 1e-6


def test_tiers_gap_is_bridged_not_carried():
    """A method that is exact but has a 5 s gap: tier A loses coverage, tier B with a perfect
    bridge is exact; a constant-velocity carry-over through the gap (what a debug odometry does)
    would not be."""
    gt = loop()
    cut = [(t, T) for t, T in zip(gt.t, gt.T) if not (100 <= (t - gt.t[0]) / 1e8 < 150)]
    segs = [Trajectory([t for t, _ in cut if t < gt.t[100]], [T for t, T in cut if t < gt.t[100]]),
            Trajectory([t for t, _ in cut if t > gt.t[149]], [T for t, T in cut if t > gt.t[149]])]
    # the second segment starts in a wrong frame (a new chain): only relative motion may be used
    off = np.eye(4)
    off[:3, 3] = [5.0, -3.0, 1.0]
    segs[1] = Trajectory(list(segs[1].t), [off @ T for T in segs[1].T])
    a = interval_errors(segs, gt, 100_000_000)
    assert 0.8 < a['coverage'] < 0.9 and a['trans_rms_m'] < 1e-9
    traj, share = bridged(segs, gt, gt)
    assert 0.1 < share < 0.2
    assert ate(traj, gt)[0] < 1e-6


def test_segmented_tum_round_trip(tmp_path):
    gt = loop()
    segs = [Trajectory(list(gt.t[:50]), list(gt.T[:50])), Trajectory(list(gt.t[50:]), list(gt.T[50:]))]
    p = tmp_path / 's.tum'
    write_segmented_tum(str(p), segs)
    back = read_segmented_tum(str(p))
    assert [len(s) for s in back] == [50, len(gt) - 50]
