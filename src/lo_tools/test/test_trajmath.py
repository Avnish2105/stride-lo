"""trajmath: TUM round trip, ATE invariance to a rigid offset, RPE of a known drift."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts'))
from trajmath import R_to_quat, Trajectory, ate, coverage, quat_to_R, read_tum, rpe, write_tum  # noqa: E402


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
