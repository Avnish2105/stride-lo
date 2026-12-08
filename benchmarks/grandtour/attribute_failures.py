#!/usr/bin/env python3
"""attribute_failures.py: why did a factor go confidently wrong? (persistent-map plan, Stage 0)

  attribute_failures.py DUMP GT_TUM T_EVENT [T_EVENT ...] [--young 30] [--png DIR]

DUMP is a `lo_replay --cloud-dump` file of the whole mission (deskewed registration clouds in the
LiDAR frame at t_ref, with STRIDE's T_odom_lidar and T_odom_base). GT_TUM is the mission's
ground truth (data/grandtour/bench/<m>/gt.tum). T_EVENT = factor end time in seconds from the
first GT stamp (as `long_map_report.py fa` prints it).

For the scan k at each event:
  T_true  = T_lidar(k-1) * (GT motion k-1 -> k, in the LiDAR frame): where STRIDE should have been
  T_lo    = STRIDE's pose; error = log(T_true^-1 T_lo)
  map     = accepted scans before k at STRIDE's own poses (what STRIDE matched against), voxel
            means at 0.2 m with the newest insertion time; age = t_k - newest insertion
  pull    = point-to-plane residual at T_true minus at T_lo: > 2 cm means the point prefers the
            wrong pose
It prints how many points pull, how old the map content they match is (young < --young s), and
how spread out they are (connected components on a 1 m grid; one compact component = an object).
"""
import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

R = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(R / 'src/lo_tools/scripts'))
from trajmath import Trajectory, inv, se3_log  # noqa: E402

ACCEPT, DEGRADED = 0, 1


def read_dump(path):
    recs = []
    with open(path, 'rb') as f:
        while True:
            h = f.read(8 + 4 + 128 + 128 + 4)
            if len(h) < 272:
                break
            t, v = struct.unpack_from('<di', h, 0)
            Tl = np.array(struct.unpack_from('<16d', h, 12)).reshape(4, 4)
            Tb = np.array(struct.unpack_from('<16d', h, 140)).reshape(4, 4)
            n = struct.unpack_from('<i', h, 268)[0]
            p = np.frombuffer(f.read(12 * n), dtype=np.float32).reshape(n, 3).astype(np.float64)
            recs.append((t, v, Tl, Tb, p))
    return recs


def read_tum(path):
    ts, Ts = [], []
    for line in open(path):
        if line.startswith('#') or not line.strip():
            continue
        x = [float(v) for v in line.split()]
        qx, qy, qz, qw = x[4:8]
        Rm = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                       [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                       [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Rm, x[1:4]
        ts.append(int(round(x[0] * 1e9)))
        Ts.append(T)
    return Trajectory(ts, Ts)


def lidar_extrinsic(recs):
    """base <- lidar from the first accepted scan (scans before INIT carry identity poses)."""
    r = next(r for r in recs if r[1] == ACCEPT)
    return inv(r[3]) @ r[2]


def tf(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def build_map(recs, k, center, radius=40.0, leaf=0.2):
    pts, tim = [], []
    for t, v, Tl, _, p in recs[:k]:
        if v not in (ACCEPT, DEGRADED) or len(p) == 0:
            continue
        w = tf(Tl, p)
        m = np.linalg.norm(w - center, axis=1) < radius
        pts.append(w[m])
        tim.append(np.full(int(m.sum()), t))
    P, Ti = np.concatenate(pts), np.concatenate(tim)
    key = np.floor(P / leaf).astype(np.int64)
    _, inv_idx = np.unique(key, axis=0, return_inverse=True)
    inv_idx = inv_idx.ravel()
    n = inv_idx.max() + 1
    cnt = np.bincount(inv_idx, minlength=n)
    mean = np.stack([np.bincount(inv_idx, P[:, d], n) for d in range(3)], 1) / cnt[:, None]
    newest = np.full(n, -np.inf)
    np.maximum.at(newest, inv_idx, Ti)
    return mean, newest


def residuals(tree, mean, q, kn=6):
    d, idx = tree.query(q, k=kn, distance_upper_bound=1.0)
    r = np.full(len(q), np.inf)
    near = np.full(len(q), -1)
    for i in range(len(q)):
        ok = np.isfinite(d[i])
        if ok.sum() < 4:
            continue
        nb = mean[idx[i][ok]]
        c = nb.mean(0)
        _, _, vt = np.linalg.svd(nb - c)
        r[i] = abs(vt[2] @ (q[i] - c))
        near[i] = idx[i][0]
    return r, near


def components(p, cell=1.0):
    """Connected components of occupied 1 m cells (26-neighbourhood); returns sizes, largest first."""
    keys = {tuple(k) for k in np.floor(p / cell).astype(int)}
    seen, sizes = set(), []
    cnt = {}
    for k in map(tuple, np.floor(p / cell).astype(int)):
        cnt[k] = cnt.get(k, 0) + 1
    for k in keys:
        if k in seen:
            continue
        stack, s = [k], 0
        seen.add(k)
        while stack:
            c = stack.pop()
            s += cnt[c]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        nb = (c[0] + dx, c[1] + dy, c[2] + dz)
                        if nb in keys and nb not in seen:
                            seen.add(nb)
                            stack.append(nb)
        sizes.append(s)
    return sorted(sizes, reverse=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dump')
    ap.add_argument('gt')
    ap.add_argument('events', nargs='+', type=float)
    ap.add_argument('--young', type=float, default=30.0)
    ap.add_argument('--png', default=None)
    a = ap.parse_args()
    recs = read_dump(a.dump)
    gt = read_tum(a.gt)
    t0 = gt.t[0] * 1e-9
    T_bl = lidar_extrinsic(recs)
    tref = np.array([r[0] for r in recs])
    for ev in a.events:
        te = t0 + ev
        k = int(np.argmin(abs(tref - te)))
        if abs(tref[k] - te) > 0.06 or k == 0:
            print(f't={ev:7.1f}: no scan at the event (nearest {tref[k] - te:+.3f} s)')
            continue
        t, v, Tl, _, p = recs[k]
        Gp, Gk = gt.at(int(tref[k - 1] * 1e9)), gt.at(int(t * 1e9))
        if Gp is None or Gk is None:
            print(f't={ev:7.1f}: no GT')
            continue
        T_true = recs[k - 1][2] @ inv(T_bl) @ (inv(Gp) @ Gk) @ T_bl
        e = se3_log(inv(T_true) @ Tl)
        mean, newest = build_map(recs, k, Tl[:3, 3])
        tree = cKDTree(mean)
        r_lo, near_lo = residuals(tree, mean, tf(Tl, p))
        r_tr, _ = residuals(tree, mean, tf(T_true, p))
        val = (np.minimum(r_lo, r_tr) < 0.3)
        pull = val & (r_tr - r_lo > 0.02)
        push = val & (r_lo - r_tr > 0.02)
        age = t - newest[near_lo[pull]] if pull.any() else np.zeros(0)
        age_all = t - newest[near_lo[val & (near_lo >= 0)]]
        old_share_all = float((age_all > a.young).mean()) if len(age_all) else 0.0
        comp = components(tf(Tl, p[pull])) if pull.any() else []
        print(f't={ev:7.1f} scan {k} verdict {v}: error {math.degrees(np.linalg.norm(e[:3])):.2f}°/'
              f'{1e3 * np.linalg.norm(e[3:]):.0f} mm (dir {np.round(e[3:] / max(np.linalg.norm(e[3:]), 1e-9), 2)}), '
              f'{val.sum()}/{len(p)} matched, old share of matches {old_share_all:.2f}')
        print(f'      pulling to the wrong pose {pull.sum()} ({pull.sum() / max(val.sum(), 1):.2f}), '
              f'toward truth {push.sum()}; pulling points matched old content {float((age > a.young).mean()) if len(age) else 0:.2f} '
              f'(age p50 {np.median(age) if len(age) else 0:.0f} s); components {comp[:5]} of {sum(comp)}')
        if a.png:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(8, 8))
            ma = t - newest
            ax.scatter(mean[:, 0], mean[:, 1], s=0.3, c=np.where(ma > a.young, 'tab:blue', '0.7'))
            w = tf(Tl, p)
            ax.scatter(w[val & ~pull, 0], w[val & ~pull, 1], s=2, c='k')
            ax.scatter(w[pull, 0], w[pull, 1], s=4, c='r')
            ax.set_aspect('equal')
            ax.set_title(f'{Path(a.dump).stem} t={ev:.1f}: red pulls to wrong pose, blue = old map')
            Path(a.png).mkdir(parents=True, exist_ok=True)
            fig.savefig(Path(a.png) / f'{Path(a.dump).stem}_{ev:.1f}.png', dpi=90)
            plt.close(fig)


if __name__ == '__main__':
    main()
