#!/usr/bin/env python3
"""long_map_report.py: numbers for the long-map study (DECISIONS I53, LIO_REPORT §7).

  long_map_report.py cmp OUT_ROOT METHOD [METHOD ...] [--missions M ...]
      symlink root for benchmark.py: gt, bridge, fastlio2 + each METHOD's .tum (and its
      _debug_odom / LIO variants when present) from data/grandtour/bench_v2.
  long_map_report.py fa RUN [RUN ...] [--missions M ...]
      false accepts (factor NEES > 40 vs GT) of data/grandtour/lio/stride_RUN (or lio/stride for
      RUN = base), attributed like data/grandtour/tools/fa_vs_bridge.py (GT glitch / STRIDE /
      unclear; the STRIDE rule takes the same 0.3 deg rotation floor as the GT-glitch rule, so a
      pure translation error such as I52's LEICA-1 counts as STRIDE; the gate counts unclear ones
      as STRIDE too) and, for STRIDE-caused and unclear ones, split by cause from the per-scan log:
        long-map/dynamic   a long-map correction in the factor span while the last carving saw
                           free-space conflicts (conflict ratio >= 0.05) or dynamic rays (>= 0.5)
        long-map/degeneracy  a correction in the span of a scan with degenerate directions
        long-map/stale-drift any other span with a long-map correction
        not long-map       no long-map correction in the span (today's STRIDE failure modes)
  long_map_report.py checks RUN [--missions M ...]
      long-map status counters, flushes, per-scan timing p50/p99 (all scans), peak RSS.
"""
import argparse
import csv
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

R = Path(__file__).resolve().parents[2]
G = R / 'data/grandtour'
sys.path.insert(0, str(R / 'src/lo_tools/scripts'))


def clean_missions():
    hat = json.load(open(G / 'three_hat.json'))
    bad = {n for n, v in hat.items() if v['gt_mm'] >= 5.0} | {'ICE-1'}
    return sorted(n for n in hat if n not in bad and (G / 'ros2' / n).exists())


def run_dir(run):
    return G / 'lio' / ('stride' if run == 'base' else f'stride_{run}')


# ------------------------------------------------------------------------------------------ cmp
def cmd_cmp(a):
    out = Path(a.out_root)
    for m in a.missions or clean_missions():
        d = out / m
        d.mkdir(parents=True, exist_ok=True)
        links = {'gt.tum': G / 'bench' / m / 'gt.tum', 'bridge.tum': G / 'bench' / m / 'bridge.tum',
                 'fastlio2.tum': G / 'bench' / m / 'fastlio2.tum'}
        for meth in a.methods:
            for f in glob.glob(str(G / 'bench_v2' / m / f'{meth}*.tum')):
                links[os.path.basename(f)] = Path(f)
            ex = G / 'bench_v2' / m / f'{meth}.extra.json'
            if ex.exists():
                links[ex.name] = ex
        for name, src in links.items():
            if not src.exists():
                continue
            dst = d / name
            if dst.is_symlink() or dst.exists():
                dst.unlink()
            dst.symlink_to(src)
    print(f'{out}: {len(a.missions or clean_missions())} missions')


# ------------------------------------------------------------------------------------------- fa
def read_scans(path):
    rows = []
    if not path.exists():
        return rows
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.append(r)
    return rows


def fa_one(args):
    root, n = args
    from evaluate import read_bag, stamp_ns, Trajectory, pose_to_T, se3_log, inv
    bag = Path(root) / f'{n}.d' / n
    if not bag.exists():
        return n, None, []
    d, _ = read_bag(str(bag), ['/stride_lo/factor', '/ground_truth/odom'])
    b, _ = read_bag(str(G / 'ros2' / n), ['/bridge/odom'])
    tr = lambda ms: Trajectory([stamp_ns(m.header.stamp) for m in ms], [pose_to_T(m.pose.pose) for m in ms])
    gt, br = tr(d['/ground_truth/odom']), tr(b['/bridge/odom'])
    scans = read_scans(Path(root) / f'{n}.d' / f'{n}.scans.csv')
    st = np.array([float(r['t_ref']) for r in scans]) if scans else np.zeros(0)
    t0 = gt.t[0] * 1e-9
    out = []

    def disc(A, B):
        x = se3_log(inv(A) @ B)
        return np.degrees(np.linalg.norm(x[:3])), 1e3 * np.linalg.norm(x[3:])
    for f in d['/stride_lo/factor']:
        ti, tj = stamp_ns(f.stamp_i), stamp_ns(f.stamp_j)
        Gi, Gj, Bi, Bj = gt.at(ti), gt.at(tj), br.at(ti), br.at(tj)
        if any(x is None for x in (Gi, Gj, Bi, Bj)):
            continue
        dG, dB, dS = inv(Gi) @ Gj, inv(Bi) @ Bj, pose_to_T(f.t_ij)
        xi = se3_log(inv(dG) @ dS)
        C = np.array(f.covariance).reshape(6, 6)
        nees = float(xi @ np.linalg.solve(C, xi))
        if nees <= 40:
            continue
        sg, sb, gb = disc(dS, dG), disc(dS, dB), disc(dG, dB)
        if (sb[0] < sg[0] / 2 or sg[0] < 0.3) and (sb[1] < sg[1] / 2 or sg[1] < 20):
            verdict = 'GT glitch'
        elif (gb[0] < sg[0] / 2 or sg[0] < 0.3) and gb[1] < max(sg[1] / 2, 20):
            verdict = 'STRIDE'
        else:
            verdict = 'unclear'
        cause = '-'
        if verdict != 'GT glitch':
            # scans whose reference time lies in (t_i, t_j] (+ one scan period of slack)
            lo, hi = ti * 1e-9 - 0.11, tj * 1e-9 + 1e-3
            sel = [scans[k] for k in np.nonzero((st > lo) & (st <= hi))[0]] if len(st) else []
            used = [r for r in sel if r['long_status'] == 'used' and
                    (float(r['applied_t']) > 0 or float(r['applied_r_deg']) > 0)]
            if not used:
                cause = 'not long-map'
            elif any(float(r['conflict_ratio']) >= 0.05 or float(r['dynamic_ratio']) >= 0.5 for r in sel):
                cause = 'long-map/dynamic'
            elif any(int(r['num_degenerate']) > 0 for r in sel):
                cause = 'long-map/degeneracy'
            else:
                cause = 'long-map/stale-drift'
        out.append((n, tj * 1e-9 - t0, nees, sg, sb, gb, verdict, cause))
    return n, True, out


def cmd_fa(a):
    ms = a.missions or clean_missions()
    for run in a.runs:
        root = run_dir(run)
        with ProcessPoolExecutor(a.workers) as ex:
            res = list(ex.map(fa_one, [(str(root), m) for m in ms]))
        rows = [r for _, ok, rs in res if ok for r in rs]
        missing = [n for n, ok, _ in res if not ok]
        stride = [r for r in rows if r[6] != 'GT glitch']
        causes = {}
        for r in stride:
            causes[r[7]] = causes.get(r[7], 0) + 1
        print(f'## {run}: {len(ms) - len(missing)} missions, false accepts {len(rows)} '
              f'(GT glitch {sum(r[6] == "GT glitch" for r in rows)}, STRIDE '
              f'{sum(r[6] == "STRIDE" for r in rows)}, unclear {sum(r[6] == "unclear" for r in rows)}; '
              f'gate count {len(stride)})'
              + (f'  missing: {" ".join(missing)}' if missing else ''))
        if causes:
            print('   STRIDE-caused/unclear by cause: ' + ', '.join(f'{k} {v}' for k, v in sorted(causes.items())))
        for n, t, e, sg, sb, gb, v, c in sorted(rows, key=lambda r: (r[0], r[1])):
            print(f'   {n:8s} t={t:6.1f} NEES={e:6.0f} STRIDE-GT {sg[0]:5.2f}°/{sg[1]:5.0f}mm '
                  f'STRIDE-robot {sb[0]:5.2f}°/{sb[1]:5.0f}mm GT-robot {gb[0]:5.2f}°/{gb[1]:5.0f}mm '
                  f'{v} [{c}]')


# --------------------------------------------------------------------------------------- checks
def cmd_checks(a):
    ms = a.missions or clean_missions()
    root = run_dir(a.run)
    status, flushes, resets, inserted, peak, lostn = {}, 0, 0, 0, [], 0
    total_ms, long_ms = [], []
    for m in ms:
        sj = root / f'{m}.d' / f'{m}.summary.json'
        if not sj.exists():
            continue
        s = json.load(open(sj))
        lostn += s.get('losts', 0)
        if 'peak_rss_mb' in s:
            peak.append((s['peak_rss_mb'], m))
        lm = s.get('long_map')
        if lm:
            flushes += lm['flushes']
            resets += lm['resets']
            inserted += lm['inserted']
            for k, v in lm['status'].items():
                status[k] = status.get(k, 0) + v
        for r in read_scans(root / f'{m}.d' / f'{m}.scans.csv'):
            total_ms.append(float(r['total_ms']))
            long_ms.append(float(r['long_ms']))
    print(f'## {a.run}: {len(ms)} missions, losts {lostn}')
    if total_ms:
        t = np.array(total_ms)
        lt = np.array(long_ms)
        print(f'   per-scan time [ms] (all {len(t)} scans): p50 {np.percentile(t, 50):.1f} '
              f'p99 {np.percentile(t, 99):.1f} max {t.max():.1f}; long-map stage p50 '
              f'{np.percentile(lt, 50):.2f} p99 {np.percentile(lt, 99):.2f}')
    if peak:
        pk = max(peak)
        print(f'   peak RSS [MB]: max {pk[0]:.0f} ({pk[1]}), median {np.median([p for p, _ in peak]):.0f}')
    if status:
        tot = sum(status.values())
        print(f'   long map: flushes {flushes}, resets {resets}, clean scans inserted {inserted}')
        print('   status: ' + ', '.join(f'{k} {v} ({100.0 * v / tot:.1f} %)' for k, v in status.items() if v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('cmp')
    p.add_argument('out_root')
    p.add_argument('methods', nargs='+')
    p.add_argument('--missions', nargs='*')
    p = sub.add_parser('fa')
    p.add_argument('runs', nargs='+')
    p.add_argument('--missions', nargs='*')
    p.add_argument('--workers', type=int, default=6)
    p = sub.add_parser('checks')
    p.add_argument('run')
    p.add_argument('--missions', nargs='*')
    a = ap.parse_args()
    {'cmp': cmd_cmp, 'fa': cmd_fa, 'checks': cmd_checks}[a.cmd](a)


if __name__ == '__main__':
    main()
