#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""ROS-free trajectory math shared by evaluate.py, time_offset.py and benchmark.py.

SE(3) as 4x4 numpy arrays; tangent vectors rotation first [omega; rho] (GTSAM Pose3 order).
Time stamps are int64 nanoseconds. TUM files: `t x y z qx qy qz qw`, t in seconds.
"""
import math

import numpy as np


# ---------------------------------------------------------------- SE(3), rotation first
def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_to_T(p):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
    T[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return T


def so3_log(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    th = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if th < 1e-9:
        return 0.5 * w
    if math.pi - th < 1e-6:   # near pi: use the symmetric part
        A = (R + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(A)))
        v = A[:, k] / math.sqrt(max(A[k, k], 1e-12))
        return th * v
    return th / (2.0 * math.sin(th)) * w


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def se3_log(T):
    """Rotation-first tangent [omega; rho] (GTSAM Pose3::Logmap)."""
    w = so3_log(T[:3, :3])
    th = np.linalg.norm(w)
    W = skew(w)
    if th < 1e-9:
        Vinv = np.eye(3) - 0.5 * W
    else:
        Vinv = np.eye(3) - 0.5 * W + (1.0 / th ** 2) * (1 - (th * math.sin(th)) / (2 * (1 - math.cos(th)))) * W @ W
    return np.concatenate([w, Vinv @ T[:3, 3]])


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def so3_exp(w):
    th = float(np.linalg.norm(w))
    K = skew(w)
    if th < 1e-12:
        return np.eye(3) + K
    return np.eye(3) + math.sin(th) / th * K + (1 - math.cos(th)) / th ** 2 * K @ K


def gyro_rotation(t_ns, w, a_ns, b_ns):
    """Rotation from time a to b (a <= b) integrated from gyro samples w (N x 3, rad/s; between
    two stamps the mean of the two samples), expressed in the gyro frame at a."""
    R = np.eye(3)
    i = max(int(np.searchsorted(t_ns, a_ns, side='right')) - 1, 0)
    t = a_ns
    while t < b_ns and i < len(t_ns):
        t_next = t_ns[i + 1] if i + 1 < len(t_ns) else b_ns
        dt = (min(t_next, b_ns) - t) * 1e-9
        if dt > 0:
            wi = 0.5 * (w[i] + w[i + 1]) if i + 1 < len(t_ns) else w[i]
            R = R @ so3_exp(wi * dt)
        t = min(t_next, b_ns)
        i += 1
    return R


def anchored_rotation(gt, t_ns, w, ti, tj):
    """Relative rotation ti -> tj from ground truth at its own stamps nearest ti and tj, bridged to
    ti and tj with the gyro (gyro frame = GT body frame). Interpolating a 10 Hz GT across fast
    handheld turns is off by up to ~1.6 deg per 0.1 s (Hilti 2022 Exp14), more than a factor's
    own error; the gyro over the few-ms gaps is not. Returns (R, largest gap [s]) or (None, 0)."""
    if len(gt) < 2:
        return None, 0.0
    a = int(np.argmin(np.abs(gt.t - ti)))
    b = int(np.argmin(np.abs(gt.t - tj)))
    Ra = gyro_rotation(t_ns, w, ti, gt.t[a]) if gt.t[a] >= ti else gyro_rotation(t_ns, w, gt.t[a], ti).T
    Rb = gyro_rotation(t_ns, w, gt.t[b], tj) if tj >= gt.t[b] else gyro_rotation(t_ns, w, tj, gt.t[b]).T
    R = Ra @ (gt.T[a][:3, :3].T @ gt.T[b][:3, :3]) @ Rb
    return R, max(abs(int(gt.t[a]) - ti), abs(int(gt.t[b]) - tj)) * 1e-9


def slerp_R(R0, R1, a):
    w = so3_log(R0.T @ R1)
    th = np.linalg.norm(w)
    if th < 1e-12:
        return R0
    k = w / th
    K = skew(k)
    t = a * th
    return R0 @ (np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K)


class Trajectory:
    def __init__(self, stamps, poses):
        order = np.argsort(stamps)
        self.t = np.asarray(stamps, dtype=np.int64)[order]
        self.T = [poses[i] for i in order]

    def __len__(self):
        return len(self.t)

    def at(self, t, max_gap_ns=200_000_000):
        i = int(np.searchsorted(self.t, t))
        if i < len(self.t) and self.t[i] == t:
            return self.T[i]
        if i == 0 or i >= len(self.t):
            return None
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > max_gap_ns:
            return None
        a = (t - t0) / (t1 - t0)
        T = np.eye(4)
        T[:3, :3] = slerp_R(self.T[i - 1][:3, :3], self.T[i][:3, :3], a)
        T[:3, 3] = (1 - a) * self.T[i - 1][:3, 3] + a * self.T[i][:3, 3]
        return T


def path_length(traj):
    return sum(float(np.linalg.norm(traj.T[k][:3, 3] - traj.T[k - 1][:3, 3])) for k in range(1, len(traj)))


def rpe(lo, gt, segment, chain_of=None):
    """Relative translation error [%] and rotation error [deg/m] over GT segments of `segment`
    metres (one every 5 poses): (mean trans, mean rot, count, per-segment trans list, rot list)."""
    pairs = [(t, T, gt.at(t)) for t, T in zip(lo.t, lo.T)]
    pairs = [(t, T, G) for t, T, G in pairs if G is not None]
    if len(pairs) < 2:
        return float('nan'), float('nan'), 0, [], []
    dist = [0.0]
    for k in range(1, len(pairs)):
        dist.append(dist[-1] + float(np.linalg.norm(pairs[k][2][:3, 3] - pairs[k - 1][2][:3, 3])))
    et, er = [], []
    j = 0
    for i in range(0, len(pairs), 5):
        j = max(j, i)
        while j < len(pairs) and dist[j] - dist[i] < segment:
            j += 1
        if j >= len(pairs):
            break
        if chain_of is not None and chain_of(pairs[i][0]) != chain_of(pairs[j][0]):
            continue
        d_gt = inv(pairs[i][2]) @ pairs[j][2]
        d_lo = inv(pairs[i][1]) @ pairs[j][1]
        e = inv(d_gt) @ d_lo
        L = dist[j] - dist[i]
        et.append(float(np.linalg.norm(e[:3, 3]) / L * 100.0))
        er.append(float(math.degrees(np.linalg.norm(so3_log(e[:3, :3]))) / L))
    if not et:
        return float('nan'), float('nan'), 0, [], []
    return float(np.mean(et)), float(np.mean(er)), len(et), et, er


# ---------------------------------------------------------------- TUM files, ATE
def R_to_quat(R):
    """Rotation matrix -> (x, y, z, w), w >= 0."""
    tr = np.trace(R)
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(1.0 + R[i, i] - R[j, j] - R[k, k], 1e-12))
        q = [0.0, 0.0, 0.0, (R[k, j] - R[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def read_tum(path):
    """TUM file -> Trajectory (comment lines '#' and blank lines skipped)."""
    stamps, poses = [], []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith('#'):
                continue
            v = s.replace(',', ' ').split()
            if len(v) < 8:
                continue
            t, x, y, z, qx, qy, qz, qw = (float(u) for u in v[:8])
            T = np.eye(4)
            T[:3, :3] = quat_to_R(qx, qy, qz, qw)
            T[:3, 3] = [x, y, z]
            stamps.append(int(round(t * 1e9)))
            poses.append(T)
    return Trajectory(stamps, poses)


def write_tum(path, traj):
    with open(path, 'w') as f:
        f.write('# timestamp x y z qx qy qz qw\n')
        for t, T in zip(traj.t, traj.T):
            q = R_to_quat(T[:3, :3])
            p = T[:3, 3]
            f.write(f'{int(t) // 1_000_000_000}.{int(t) % 1_000_000_000:09d} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} '
                    f'{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}\n')


def umeyama_se3(P, Q):
    """Rigid (no scale) T minimising sum |Q_k - T P_k|^2; P, Q are N x 3."""
    mp, mq = P.mean(axis=0), Q.mean(axis=0)
    H = (P - mp).T @ (Q - mq)
    U, _, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = mq - R @ mp
    return T


def ate(est, gt):
    """Absolute trajectory error after rigid alignment over all matched poses.
    Returns (rmse_m, mean_m, max_m, matched, rot_rmse_deg)."""
    pairs = [(T, gt.at(t)) for t, T in zip(est.t, est.T)]
    pairs = [(T, G) for T, G in pairs if G is not None]
    if len(pairs) < 3:
        return float('nan'), float('nan'), float('nan'), len(pairs), float('nan')
    P = np.array([T[:3, 3] for T, _ in pairs])
    Q = np.array([G[:3, 3] for _, G in pairs])
    A = umeyama_se3(P, Q)
    e = np.linalg.norm((A[:3, :3] @ P.T).T + A[:3, 3] - Q, axis=1)
    er = [math.degrees(np.linalg.norm(so3_log(G[:3, :3].T @ A[:3, :3] @ T[:3, :3]))) for T, G in pairs]
    return (float(np.sqrt(np.mean(e ** 2))), float(np.mean(e)), float(np.max(e)), len(pairs),
            float(np.sqrt(np.mean(np.square(er)))))


def coverage(est, gt, max_gap_ns=200_000_000):
    """Fraction of the GT time span (est overlap) that has an estimate within max_gap_ns."""
    if len(est) < 2 or len(gt) < 2:
        return 0.0
    t0, t1 = int(gt.t[0]), int(gt.t[-1])
    covered = 0
    for a, b in zip(est.t[:-1], est.t[1:]):
        if b - a <= max_gap_ns:
            lo, hi = max(int(a), t0), min(int(b), t1)
            covered += max(0, hi - lo)
    return covered / max(1, t1 - t0)


# ---------------------------------------------------------------- sparse checkpoints

def checkpoint_ate(est, points, max_gap_ns=200_000_000):
    """Position error at surveyed checkpoints after one rigid alignment (Umeyama, no scale).

    points: list of (t_ns, xyz, env). est is interpolated at each checkpoint time (checkpoints
    outside the estimate or in a gap > max_gap_ns are skipped). Returns a dict: rmse/mean/max [m],
    n, per-env RMSE, and drift_pct: the mean over consecutive checkpoint pairs of
    |aligned est displacement - GT displacement| / est path length between them * 100.
    """
    m = []
    for t, q, env in sorted(points, key=lambda p: p[0]):
        T = est.at(t, max_gap_ns)
        if T is not None:
            m.append((int(t), T[:3, 3].copy(), np.asarray(q, dtype=float), env))
    out = {'n': len(m), 'n_total': len(points)}
    if len(m) < 3:
        return {**out, 'rmse': float('nan'), 'mean': float('nan'), 'max': float('nan'), 'per_env': {},
                'drift_pct': float('nan')}
    P = np.array([p for _, p, _, _ in m])
    Q = np.array([q for _, _, q, _ in m])
    A = umeyama_se3(P, Q)
    Pa = (A[:3, :3] @ P.T).T + A[:3, 3]
    e = np.linalg.norm(Pa - Q, axis=1)
    per_env = {}
    for env in sorted({x[3] for x in m}):
        sel = np.array([x[3] == env for x in m])
        per_env[env] = {'rmse': float(np.sqrt(np.mean(e[sel] ** 2))), 'n': int(sel.sum())}
    drift = []
    for k in range(1, len(m)):
        i0 = int(np.searchsorted(est.t, m[k - 1][0]))
        i1 = int(np.searchsorted(est.t, m[k][0]))
        seg = [m[k - 1][1]] + [est.T[j][:3, 3] for j in range(i0, i1)] + [m[k][1]]
        L = sum(float(np.linalg.norm(b - a)) for a, b in zip(seg[:-1], seg[1:]))
        if L > 1.0:
            d = np.linalg.norm((Pa[k] - Pa[k - 1]) - (Q[k] - Q[k - 1]))
            drift.append(float(d) / L * 100.0)
    seg = segment_rmse(est, m)
    return {**out, 'rmse': float(np.sqrt(np.mean(e ** 2))), 'mean': float(np.mean(e)), 'max': float(np.max(e)),
            'per_env': per_env, 'drift_pct': float(np.mean(drift)) if drift else float('nan'),
            **seg, 'errors': [(t, env, float(x)) for (t, _, _, env), x in zip(m, e)]}


def segment_rmse(est, m):
    """Checkpoint RMSE with one rigid fit per unbroken segment of the estimate.

    The estimate is split where consecutive poses are further apart than
    max(0.5 s, 5 x its median pose spacing) (dropouts, not keyframe spacing); segments with fewer
    than 3 checkpoints are left out. m: [(t_ns, est_xyz, gt_xyz, env)] sorted by time.
    Returns seg_rmse [m], seg_n (checkpoints used), seg_count (segments used), breaks."""
    t = est.t
    dt = np.diff(t)
    thr = max(500_000_000, 5 * int(np.median(dt))) if len(dt) else 0
    cuts = t[1:][dt > thr]                # a break lies just before each of these stamps
    groups = {}
    for x in m:
        groups.setdefault(int(np.searchsorted(cuts, x[0], side='right')), []).append(x)
    err = []
    used = 0
    for g in groups.values():
        if len(g) < 3:
            continue
        P = np.array([x[1] for x in g])
        Q = np.array([x[2] for x in g])
        A = umeyama_se3(P, Q)
        err.extend(np.linalg.norm((A[:3, :3] @ P.T).T + A[:3, 3] - Q, axis=1))
        used += 1
    return {'seg_rmse': float(np.sqrt(np.mean(np.square(err)))) if err else float('nan'),
            'seg_n': len(err), 'seg_count': used, 'breaks': int(len(cuts))}


# ---------------------------------------------------------------- scope-aware scoring (tiers A/B)
# A method's output is a list of SEGMENTS (Trajectory each): stretches where consecutive poses are
# linked by the method's own motion estimate. A STRIDE chain of factors is one segment (built from
# the factors, never from the debug odometry); another library's trajectory is split at time gaps.
# Scoring never crosses a segment boundary with the method's own estimate (tier A), and fills the
# boundaries with the SAME bridge motion for every method ("bridged" scoring).

def read_segmented_tum(path, max_gap_ns=200_000_000):
    """TUM file -> list of Trajectory segments. A 9th column, when present, is the segment id
    (written by to_tum.py --factors); otherwise a new segment starts at a time gap > max_gap_ns."""
    rows = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith('#'):
                continue
            v = s.replace(',', ' ').split()
            if len(v) < 8:
                continue
            rows.append([float(u) for u in v[:9]])
    segs, cur, last_id, last_t = [], ([], []), None, None
    for r in rows:
        t = int(round(r[0] * 1e9))
        seg_id = r[8] if len(r) > 8 else None
        brk = (last_t is not None and ((seg_id is not None and seg_id != last_id) or
                                       (seg_id is None and t - last_t > max_gap_ns)))
        if brk and cur[0]:
            segs.append(Trajectory(*cur))
            cur = ([], [])
        T = np.eye(4)
        T[:3, :3] = quat_to_R(*r[4:8])
        T[:3, 3] = r[1:4]
        cur[0].append(t)
        cur[1].append(T)
        last_id, last_t = seg_id, t
    if cur[0]:
        segs.append(Trajectory(*cur))
    return segs


def write_segmented_tum(path, segs):
    with open(path, 'w') as f:
        f.write('# timestamp x y z qx qy qz qw segment\n')
        for k, s in enumerate(segs):
            for t, T in zip(s.t, s.T):
                q = R_to_quat(T[:3, :3])
                p = T[:3, 3]
                f.write(f'{int(t) // 1_000_000_000}.{int(t) % 1_000_000_000:09d} {p[0]:.6f} {p[1]:.6f} '
                        f'{p[2]:.6f} {q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f} {k}\n')


def _seg_rel(segs, ta, tb, max_gap_ns):
    """The method's own relative motion T_a^-1 T_b if a and b lie in one segment, else None."""
    for s in segs:
        if s.t[0] <= ta and tb <= s.t[-1]:
            A, B = s.at(ta, max_gap_ns), s.at(tb, max_gap_ns)
            if A is not None and B is not None:
                return inv(A) @ B
            return None
    return None


def grid(gt, step_ns=100_000_000):
    return np.arange(int(gt.t[0]), int(gt.t[-1]), step_ns, dtype=np.int64)


# "confidently wrong" for methods without a covariance: the same fixed thresholds for everyone
WRONG_TRANS_M = 0.05     # + WRONG_TRANS_FRAC of the GT motion
WRONG_TRANS_FRAC = 0.05
WRONG_ROT_DEG = 1.0


def interval_errors(segs, gt, dt_ns, step_ns=100_000_000, max_gap_ns=200_000_000):
    """Tier A over a common grid: for every grid start t with GT at t and t+dt, the method's
    relative motion over [t, t+dt] if both ends lie in one of its segments.
    Returns dict: coverage, trans_rms_m, rot_rms_deg, trans_p95_m, wrong_rate, n."""
    et, er, wrong, total = [], [], 0, 0
    for t in grid(gt, step_ns):
        ga, gb = gt.at(int(t)), gt.at(int(t) + dt_ns)
        if ga is None or gb is None:
            continue
        total += 1
        rel = _seg_rel(segs, int(t), int(t) + dt_ns, max_gap_ns)
        if rel is None:
            continue
        G = inv(ga) @ gb
        E = inv(G) @ rel
        tr = float(np.linalg.norm(E[:3, 3]))
        ro = math.degrees(float(np.linalg.norm(so3_log(E[:3, :3]))))
        et.append(tr)
        er.append(ro)
        if tr > WRONG_TRANS_M + WRONG_TRANS_FRAC * float(np.linalg.norm(G[:3, 3])) or ro > WRONG_ROT_DEG:
            wrong += 1
    n = len(et)
    nan = float('nan')
    return {'n': n, 'coverage': n / total if total else nan,
            'trans_rms_m': float(np.sqrt(np.mean(np.square(et)))) if n else nan,
            'trans_p95_m': float(np.percentile(et, 95)) if n else nan,
            'rot_rms_deg': float(np.sqrt(np.mean(np.square(er)))) if n else nan,
            'wrong_rate': wrong / n if n else nan}


def bridged(segs, bridge, gt, step_ns=100_000_000, max_gap_ns=200_000_000):
    """Tier B: one trajectory over the GT span on the common grid. Each grid step uses the
    method's own motion when both ends lie in one of its segments, else the bridge's motion
    (the backend's stand-in, the same for every method). Starts at the GT pose (no alignment
    advantage; ATE still aligns rigidly). Returns (Trajectory, bridged_share)."""
    ts = grid(gt, step_ns)
    T = gt.at(int(ts[0]))
    stamps, poses, n_br, n = [int(ts[0])], [T.copy()], 0, 0
    for a, b in zip(ts[:-1], ts[1:]):
        rel = _seg_rel(segs, int(a), int(b), max_gap_ns)
        if rel is None:
            A, B = bridge.at(int(a), max_gap_ns), bridge.at(int(b), max_gap_ns)
            rel = inv(A) @ B if A is not None and B is not None else np.eye(4)
            n_br += 1
        n += 1
        T = T @ rel
        stamps.append(int(b))
        poses.append(T.copy())
    return Trajectory(stamps, poses), (n_br / n if n else float('nan'))
