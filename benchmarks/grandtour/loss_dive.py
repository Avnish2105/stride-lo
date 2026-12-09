#!/usr/bin/env python3
"""Where and why does a method's raw trajectory lose to a reference? Per-mission accuracy dive.

  loss_dive.py [--root data/grandtour/bench_v2] [--method stride_pm8] [--ref fastlio2]
               [--scans data/grandtour/lio/stride_pm8] [--missions M ...]
               [--out data/grandtour/lio/acc/dive.json]

Tier C view (raw trajectories, as published): each trajectory is rigidly aligned to GT on its
positions (Umeyama SE3, as benchmark.py), then on a 1 Hz GT grid:
  - error timeline: horizontal / vertical position error, heading (yaw) and tilt error of the
    aligned orientation (world frame);
  - local drift: relative-pose error over 10 s and 30 s windows starting at each second (no
    alignment involved: what the method gets wrong locally, wherever it happens);
  - conditions: GT speed, yaw rate, tilt, climb rate, revisit (within 3 m of a place left > 30 s
    earlier), and from the method's per-scan log (lo_replay --scan-log): reject share, degenerate
    share, old-map share, OLD_MAP_USED / MOVING_OBJECT_REMOVED / SEED_NO_GRAPH / SPANS_GAP shares.
A STRIDE factor file with more than one segment (a chain break) is not one raw trajectory: the
second segment restarts at the origin. The dive then uses <method>_debug_odom.tum and says so.
Pooled over the missions the method loses, it bins the 10 s drift of both methods by condition:
which conditions carry the method's excess drift.
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'lo_tools', 'scripts'))
from trajmath import read_tum, read_segmented_tum, umeyama_se3, se3_log, so3_log, inv  # noqa: E402

NS = 1_000_000_000
FLAGS = {'old_map': 1 << 13, 'moving': 1 << 14, 'seed_no_graph': 1 << 3, 'spans_gap': 1 << 8,
         'degenerate_flag': 1 << 7, 'after_recovery': 1 << 9, 'deskew_fallback': 1 << 1}


def interp(traj, ts):
    """Poses of traj at stamps ts (ns), None where uncovered (gap > 0.2 s)."""
    return [traj.at(int(t)) for t in ts]


def yaw_of(R):
    return math.atan2(R[1, 0], R[0, 0])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_bins(path, t0, n):
    """Per-second aggregates of the per-scan log."""
    out = {k: np.full(n, np.nan) for k in
           ['reject', 'degenerate', 'old_share', 'guard'] + list(FLAGS)}
    if not os.path.exists(path):
        return out
    acc = [dict() for _ in range(n)]
    for r in csv.DictReader(open(path)):
        k = int(float(r['t_ref']) - t0)
        if k < 0 or k >= n:
            continue
        a = acc[k]
        a['n'] = a.get('n', 0) + 1
        ok = r['verdict'] in ('ACCEPT', 'DEGRADED')
        a['reject'] = a.get('reject', 0) + (0 if ok else 1)
        a['degenerate'] = a.get('degenerate', 0) + (1 if int(r.get('num_degenerate') or 0) > 0 else 0)
        os_ = float(r.get('old_share') or -1)
        if os_ >= 0:
            a['old_sum'] = a.get('old_sum', 0) + os_
            a['old_n'] = a.get('old_n', 0) + 1
        a['guard'] = a.get('guard', 0) + (1 if float(r.get('guard_dev_m') or -1) >= 0 else 0)
        fl = int(r.get('flags') or 0)
        for name, bit in FLAGS.items():
            a[name] = a.get(name, 0) + (1 if fl & bit else 0)
    for k, a in enumerate(acc):
        if not a.get('n'):
            continue
        for key in ['reject', 'degenerate', 'guard'] + list(FLAGS):
            out[key][k] = a.get(key, 0) / a['n']
        out['old_share'][k] = a['old_sum'] / a['old_n'] if a.get('old_n') else 0.0
    return out


def load_method(root, m, method):
    p = os.path.join(root, m, method + '.tum')
    if not os.path.exists(p):
        return None, None
    segs = read_segmented_tum(p)
    note = None
    if len(segs) > 1 and method.startswith('stride') and not method.endswith('debug_odom'):
        alt = os.path.join(root, m, method + '_debug_odom.tum')
        note = f'{len(segs)} factor chains (chain break): debug odometry used'
        segs = read_segmented_tum(alt) if os.path.exists(alt) else segs
    from trajmath import Trajectory
    est = Trajectory([t for s in segs for t in s.t], [T for s in segs for T in s.T])
    return est, note


def align(est, gt, ts):
    pairs = [(t, E, G) for t, E, G in zip(ts, interp(est, ts), interp(gt, ts)) if E is not None and G is not None]
    P = np.array([E[:3, 3] for _, E, _ in pairs])
    Q = np.array([G[:3, 3] for _, _, G in pairs])
    A = umeyama_se3(P, Q)
    e = np.linalg.norm((A[:3, :3] @ P.T).T + A[:3, 3] - Q, axis=1)
    return A, float(np.sqrt(np.mean(e ** 2)))


def dive(root, m, method, ref, scans_dir):
    gt = read_tum(os.path.join(root, m, 'gt.tum'))
    S, s_note = load_method(root, m, method)
    F, f_note = load_method(root, m, ref)
    if S is None or F is None:
        return None
    t0 = gt.t[0]
    n = int((gt.t[-1] - t0) // NS)
    ts1 = [t0 + k * NS for k in range(n)]
    ts10 = [t0 + k * NS // 10 for k in range(n * 10)]
    G1 = interp(gt, ts1)
    res = {'mission': m, 'method_note': s_note, 'ref_note': f_note, 'n': n}
    # GT conditions
    pos = np.array([G[:3, 3] if G is not None else [np.nan] * 3 for G in G1])
    yaw = np.array([yaw_of(G[:3, :3]) if G is not None else np.nan for G in G1])
    tilt = np.array([math.degrees(math.acos(max(-1, min(1, G[2, 2])))) if G is not None else np.nan for G in G1])
    sp = np.r_[np.nan, np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1)]
    clim = np.r_[np.nan, np.abs(np.diff(pos[:, 2]))]
    yr = np.r_[np.nan, np.degrees(np.abs([wrap(b - a) for a, b in zip(yaw[:-1], yaw[1:])]))]
    dist = np.nancumsum(np.nan_to_num(sp))
    rev = np.zeros(n)
    for k in range(n):
        if np.isnan(pos[k, 0]):
            continue
        old = pos[:max(0, k - 30)]
        if len(old):
            d = np.linalg.norm(old[:, :2] - pos[k, :2], axis=1)
            rev[k] = 1.0 if np.nanmin(d) < 3.0 else 0.0
    res['cond'] = {'speed': sp, 'yaw_rate': yr, 'tilt': tilt, 'climb': clim, 'revisit': rev, 'dist': dist}
    res['cond'].update(scan_bins(os.path.join(scans_dir, f'{m}.d', f'{m}.scans.csv'), t0 * 1e-9, n))
    for name, est in (('S', S), ('F', F)):
        A, ate = align(est, gt, ts10)
        E1 = interp(est, ts1)
        h = np.full(n, np.nan); v = np.full(n, np.nan); ye = np.full(n, np.nan); te = np.full(n, np.nan)
        xy = np.full((n, 2), np.nan)
        for k, (E, G) in enumerate(zip(E1, G1)):
            if E is None or G is None:
                continue
            Ea = A @ E
            d = Ea[:3, 3] - G[:3, 3]
            h[k], v[k] = np.linalg.norm(d[:2]), d[2]
            W = Ea[:3, :3] @ G[:3, :3].T
            ye[k] = math.degrees(yaw_of(W))
            te[k] = math.degrees(math.acos(max(-1, min(1, W[2, 2]))))
            xy[k] = Ea[:2, 3]
        out = {'ate': ate, 'h': h, 'v': v, 'yaw_err': ye, 'tilt_err': te, 'xy': xy}
        for W_s in (10, 30):
            dt = np.full(n, np.nan); dr = np.full(n, np.nan); dy = np.full(n, np.nan)
            for k in range(n - W_s):
                Ea, Eb, Ga, Gb = E1[k], E1[k + W_s], G1[k], G1[k + W_s]
                if any(x is None for x in (Ea, Eb, Ga, Gb)):
                    continue
                x = se3_log(inv(inv(Ga) @ Gb) @ (inv(Ea) @ Eb))
                dt[k] = float(np.linalg.norm(x[3:]))
                dr[k] = math.degrees(float(np.linalg.norm(x[:3])))
                dy[k] = math.degrees(float(x[2]))
            out[f'd{W_s}'], out[f'r{W_s}'], out[f'y{W_s}'] = dt, dr, dy
        res[name] = out
    res['gt_xy'] = pos[:, :2]
    return res


def windows(res, W=30, top=3):
    """Top loss windows: 30 s drift of S minus F, non-overlapping."""
    d = res['S']['d30'] - res['F']['d30']
    order = [k for k in np.argsort(-np.nan_to_num(d, nan=-1e9)) if not np.isnan(d[k])]
    pick = []
    for k in order:
        if all(abs(k - p) >= W for p in pick):
            pick.append(int(k))
        if len(pick) >= top:
            break
    out = []
    c = res['cond']
    for k in pick:
        sl = slice(k, k + W)
        mean = lambda a: float(np.nanmean(a[sl])) if np.any(~np.isnan(a[sl])) else None
        out.append({'t0': k, 'S_d30': float(res['S']['d30'][k]), 'F_d30': float(res['F']['d30'][k]),
                    'S_r30': float(res['S']['r30'][k]), 'F_r30': float(res['F']['r30'][k]),
                    'S_y30': float(res['S']['y30'][k]), 'F_y30': float(res['F']['y30'][k]),
                    **{kk: mean(c[kk]) for kk in ['speed', 'yaw_rate', 'tilt', 'climb', 'revisit', 'reject',
                                                   'degenerate', 'old_share', 'guard', 'old_map', 'moving',
                                                   'seed_no_graph', 'spans_gap']}})
    return out


def pooled(results, key_bins):
    """10 s drift of S and F binned by condition, pooled over the given missions."""
    out = {}
    for key, edges in key_bins.items():
        rows = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            s, f = [], []
            for r in results:
                c = r['cond'][key]
                n = len(c)
                for k in range(n - 10):
                    x = np.nanmean(c[k:k + 10]) if np.any(~np.isnan(c[k:k + 10])) else np.nan
                    if np.isnan(x) or not (lo <= x < hi):
                        continue
                    a, b = r['S']['d10'][k], r['F']['d10'][k]
                    if not (np.isnan(a) or np.isnan(b)):
                        s.append(a); f.append(b)
            if s:
                rows.append({'lo': lo, 'hi': hi, 'n': len(s), 'S_mm': 1e3 * float(np.median(s)),
                             'F_mm': 1e3 * float(np.median(f)), 'S_p90': 1e3 * float(np.percentile(s, 90)),
                             'F_p90': 1e3 * float(np.percentile(f, 90))})
        out[key] = rows
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='data/grandtour/bench_v2')
    ap.add_argument('--method', default='stride_pm8')
    ap.add_argument('--ref', default='fastlio2')
    ap.add_argument('--scans', default='data/grandtour/lio/stride_pm8')
    ap.add_argument('--missions', nargs='*')
    ap.add_argument('--out', default='data/grandtour/lio/acc/dive.json')
    a = ap.parse_args()
    ms = a.missions or open('data/grandtour/lio/missions31.txt').read().split()
    results = []
    for m in ms:
        r = dive(a.root, m, a.method, a.ref, a.scans)
        if r is None:
            print(m, 'missing')
            continue
        r['windows'] = windows(r)
        results.append(r)
        w = r['windows'][0] if r['windows'] else {}
        print(f"{m:8s} C ATE S {r['S']['ate']:.3f} F {r['F']['ate']:.3f}  "
              f"d10 med S {1e3*np.nanmedian(r['S']['d10']):5.1f} F {1e3*np.nanmedian(r['F']['d10']):5.1f} mm  "
              f"yaw30 S {np.nanmedian(np.abs(r['S']['y30'])):.2f} F {np.nanmedian(np.abs(r['F']['y30'])):.2f} deg  "
              f"{r['method_note'] or ''}", flush=True)
    lose = [r for r in results if r['S']['ate'] > 1.02 * r['F']['ate'] and r['F']['ate'] < 10]
    win = [r for r in results if r['S']['ate'] <= 1.02 * r['F']['ate'] and r['F']['ate'] < 10]
    bins = {'speed': [0, 0.05, 0.3, 0.6, 0.9, 9], 'yaw_rate': [0, 3, 10, 25, 360], 'tilt': [0, 4, 8, 15, 90],
            'climb': [0, 0.03, 0.1, 9], 'revisit': [0, 0.5, 1.01], 'reject': [0, 0.001, 0.1, 0.3, 1.01],
            'degenerate': [0, 0.001, 0.3, 1.01], 'old_share': [0, 0.05, 0.3, 0.6, 1.01],
            'moving': [0, 0.001, 1.01], 'seed_no_graph': [0, 0.001, 1.01]}
    def ser(r):
        o = {'mission': r['mission'], 'method_note': r['method_note'], 'n': r['n'], 'windows': r['windows']}
        for k in ('S', 'F'):
            o[k] = {'ate': r[k]['ate']}
            for kk in ('h', 'v', 'yaw_err', 'tilt_err', 'd10', 'd30', 'r30', 'y30'):
                o[k][kk] = [None if np.isnan(x) else round(float(x), 4) for x in r[k][kk]]
            o[k]['xy'] = [[None if np.isnan(x) else round(float(x), 2) for x in p] for p in r[k]['xy']]
        o['gt_xy'] = [[None if np.isnan(x) else round(float(x), 2) for x in p] for p in r['gt_xy']]
        o['cond'] = {k: [None if np.isnan(x) else round(float(x), 3) for x in v] for k, v in r['cond'].items()}
        return o
    out = {'method': a.method, 'ref': a.ref, 'lose': [r['mission'] for r in lose], 'win': [r['mission'] for r in win],
           'pooled_lose': pooled(lose, bins), 'pooled_win': pooled(win, bins),
           'missions': [ser(r) for r in results]}
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(out, open(a.out, 'w'))
    print('lose:', ' '.join(out['lose']))
    for key, rows in out['pooled_lose'].items():
        print(f'  {key:14s} ' + '  '.join(f"[{r['lo']:g},{r['hi']:g}) n{r['n']} S{r['S_mm']:.0f}/F{r['F_mm']:.0f}" for r in rows))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
