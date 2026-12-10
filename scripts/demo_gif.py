#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Render the README demo GIF from a replay of the synthetic `demo` scene (room -> 70 m corridor -> room).

  scripts/demo_gif.sh                                   # makes the bag, replays it, calls this
  scripts/demo_gif.py OUT_DIR CLOUDS.bin OUT.gif [--step 0.8] [--fps 15]

OUT_DIR is lo_replay's output (factors + ground truth), CLOUDS.bin its --cloud-dump. Top: the map
built from STRIDE's own poses, the path coloured by health, and each factor's 2-sigma translation
ellipse (true size). Bottom: every factor's translation error against ground truth and its own
3-sigma, along the corridor axis. Needs a sourced ROS 2 environment (reads the bag) and matplotlib.
"""
import argparse
import os
import struct
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Ellipse  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'src', 'stride_tools', 'scripts'))
from evaluate import read_bag, stamp_ns  # noqa: E402
from trajmath import Trajectory, inv, pose_to_T, se3_log  # noqa: E402

OK, DEG = '#2a9d8f', '#e76f51'


def read_clouds(path):
    scans = []
    with open(path, 'rb') as f:
        while True:
            head = f.read(8 + 4 + 16 * 8 * 2 + 4)
            if len(head) < 268:
                break
            t, v = struct.unpack_from('<di', head, 0)
            Tl = np.array(struct.unpack_from('<16d', head, 12)).reshape(4, 4)
            n = struct.unpack_from('<i', head, 12 + 256)[0]
            xyz = np.frombuffer(f.read(12 * n), dtype='<f4').reshape(n, 3).astype(np.float64)
            scans.append((t, v, Tl, xyz))
    return scans


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out_dir')
    ap.add_argument('clouds')
    ap.add_argument('gif')
    ap.add_argument('--step', type=float, default=0.8, help='simulated seconds per frame')
    ap.add_argument('--fps', type=float, default=15.0)
    a = ap.parse_args()

    data, _ = read_bag(a.out_dir, ['/stride_lo/factor', '/ground_truth/odom'])
    gt = Trajectory([stamp_ns(m.header.stamp) for m in data['/ground_truth/odom']],
                    [pose_to_T(m.pose.pose) for m in data['/ground_truth/odom']])
    scans = read_clouds(a.clouds)
    t0 = scans[0][0]
    # LiDAR odometry frame -> GT world (first scan), so map, path and GT overlay
    G0 = gt.at(int(round(t0 * 1e9)))
    A = G0 @ inv(scans[0][2]) if G0 is not None else np.eye(4)
    st = np.array([s[0] - t0 for s in scans])
    P = np.array([(A @ s[2])[:3, 3] for s in scans])
    V = np.array([s[1] for s in scans])
    G = np.array([T[:3, 3] for T in gt.T])
    G = np.vstack([G, P])                                       # view limits cover both
    zp = float(np.median(P[:, 2]))                              # sensor height: map slice around it

    # factors: time, translation error and sigma along x (corridor axis), 2-sigma ellipse in the world
    F = []
    for f in data['/stride_lo/factor']:
        ti, tj = stamp_ns(f.stamp_i), stamp_ns(f.stamp_j)
        Gi, Gj = gt.at(ti), gt.at(tj)
        if Gi is None or Gj is None:
            continue
        xi = se3_log(inv(inv(Gi) @ Gj) @ pose_to_T(f.t_ij))
        C = np.array(f.covariance).reshape(6, 6)[3:, 3:]
        Rw = Gi[:3, :3]
        Cw = Rw @ C @ Rw.T
        ew = Rw @ xi[3:]
        j = min(int(np.searchsorted(st, tj * 1e-9 - t0)), len(P) - 1)   # drawn on STRIDE's own path
        F.append((tj * 1e-9 - t0, abs(ew[0]), np.sqrt(max(Cw[0, 0], 0)), Cw[:2, :2], P[j], f.health))
    ft = np.array([x[0] for x in F])

    xmin, xmax = G[:, 0].min() - 6, G[:, 0].max() + 6
    ymin, ymax = G[:, 1].min() - 7, G[:, 1].max() + 7
    frames = []
    seen = np.zeros(len(scans), bool)
    grid = {}
    for k, tf in enumerate(np.arange(a.step, st[-1] + 1e-6, a.step)):
        cur = int(np.searchsorted(st, tf, side='right')) - 1
        for i in np.where(~seen[:cur + 1])[0][::2]:            # map: every 2nd scan, 0.15 m grid
            w = (A @ scans[i][2])
            q = scans[i][3] @ w[:3, :3].T + w[:3, 3]
            q = q[(q[:, 2] > zp - 0.25) & (q[:, 2] < zp + 1.2)]  # walls and furniture, not floor/ceiling
            for key in map(tuple, np.floor(q[:, :2] / 0.15).astype(int)):
                grid[key] = True
        seen[:cur + 1] = True
        fig = plt.figure(figsize=(9.6, 4.4), dpi=80)
        ax = fig.add_axes([0.02, 0.44, 0.96, 0.42])
        bx = fig.add_axes([0.08, 0.11, 0.89, 0.29])
        if grid:
            m = np.array(list(grid.keys()), float) * 0.15
            ax.scatter(m[:, 0], m[:, 1], s=0.6, c='#9aa5b1', lw=0)
        w = A @ scans[cur][2]
        q = scans[cur][3] @ w[:3, :3].T + w[:3, 3]
        ax.scatter(q[:, 0], q[:, 1], s=0.8, c='#3a86ff', lw=0)
        if cur > 0:
            seg = np.stack([P[:cur, :2], P[1:cur + 1, :2]], 1)
            ax.add_collection(LineCollection(seg, colors=[DEG if v == 1 else OK for v in V[1:cur + 1]], lw=2.0))
        last = [x for x in F if x[0] <= tf]
        if last:                                                # the newest factor's 2-sigma, true size
            x = last[-1]
            vals, vecs = np.linalg.eigh(x[3])
            ang = np.degrees(np.arctan2(vecs[1, 1], vecs[0, 1]))
            ax.add_patch(Ellipse(x[4][:2], 4 * np.sqrt(max(vals[1], 0)), 4 * np.sqrt(max(vals[0], 0)), angle=ang,
                                 fill=False, ec=DEG if x[5] else OK, lw=2.5, zorder=5))
        ax.plot(P[cur, 0], P[cur, 1], 'o', ms=5, mfc='k', mec='w', zorder=6)
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
        ax.set_aspect('equal')
        ax.set_xticks([])
        ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
        deg = V[cur] == 1
        fig.text(0.02, 0.93, f't = {tf:5.1f} s   ' + ('DEGRADED: corridor axis unobservable, Σ widened along it'
                                                    if deg else 'TRACKING: all 6 directions observed'),
                 fontsize=12, color=DEG if deg else OK, weight='bold')
        fig.text(0.02, 0.885, 'map from STRIDE\'s own poses; ellipse = 2σ of the newest factor (true size). '
                 'Drift along the corridor is expected and declared.', fontsize=8, color='#555')
        sel = ft <= tf
        if sel.any():
            e = np.array([x[1] for x in F])[sel] * 1000
            s3 = 3 * np.array([x[2] for x in F])[sel] * 1000
            h = np.array([x[5] for x in F])[sel]
            bx.scatter(ft[sel][h == 0], s3[h == 0], s=2, c=OK, lw=0, label='3σ claimed (healthy)')
            bx.scatter(ft[sel][h != 0], s3[h != 0], s=2, c=DEG, lw=0, label='3σ claimed (degraded)')
            bx.scatter(ft[sel], e, s=2, c='k', lw=0, label='actual error')
        bx.set_yscale('log')
        bx.set_ylim(0.05, 40000)
        bx.set_xlim(0, st[-1])
        bx.set_xlabel('time [s]', fontsize=9)
        bx.set_ylabel('along corridor [mm]', fontsize=9)
        bx.tick_params(labelsize=8)
        bx.legend(loc='upper right', fontsize=7, markerscale=4, frameon=False, ncol=3)
        fig.canvas.draw()
        img = Image.frombuffer('RGBA', fig.canvas.get_width_height(), fig.canvas.buffer_rgba()).convert('RGB')
        frames.append(img.quantize(colors=48, method=Image.Quantize.MEDIANCUT))
        plt.close(fig)
        if k % 20 == 0:
            print(f'frame {k} t={tf:.1f}', flush=True)
    dur = int(round(1000 / a.fps))
    frames[0].save(a.gif, save_all=True, append_images=frames[1:], duration=dur, loop=0, optimize=True)
    frames[-1].save(os.path.splitext(a.gif)[0] + '_last.png')
    print(f'{len(frames)} frames -> {a.gif} ({os.path.getsize(a.gif) / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
