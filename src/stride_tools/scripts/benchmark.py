#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Library-neutral odometry benchmark on TUM trajectories (no ROS needed).

  benchmark.py ROOT [--segments 10 50 100] [--max-gap 0.2]

ROOT holds one directory per mission:
  ROOT/<mission>/gt.tum                 ground truth, base frame (TUM: t x y z qx qy qz qw)
  ROOT/<mission>/<method>.tum           any method's trajectory, same base frame
  ROOT/<mission>/<method>.timing.csv    optional: per-scan processing time [ms], one per line
  ROOT/<mission>/<method>.extra.json    optional: method-specific metrics (STRIDE: NEES, false accepts;
                                        timing_median_ms / timing_p99_ms when there is no timing.csv)

Scope-aware tiers (ROOT/<mission>/bridge.tum = the gap bridge, e.g. the robot's leg odometry):
  A  front end: relative error on a common 10 Hz GT grid over 0.1 s and 1 s, only where the
     method has its own estimate (inside one segment), with coverage and a "wrong" rate (fixed
     thresholds, trajmath.WRONG_*). A TUM file with a 9th column is segmented by it (STRIDE's
     factors via to_tum.py --factors); otherwise it is split at time gaps > --max-gap.
  B  system: the method's motion inside its segments, the SAME bridge motion across its gaps;
     ATE and RPE of that, plus the bridged share. "bridge" alone is scored as the floor.
  C  as published: the method's raw trajectory (below).
Tier C metrics per (mission, method): ATE RMSE after a rigid (SE3, no scale) Umeyama alignment,
rotation ATE, RPE translation % and rotation deg/m over each GT path segment length (KITTI
style, no alignment needed), coverage (share of the GT time span with an estimate), and timing
median / p99. Writes ROOT/BENCH.md and ROOT/bench.json. Adding a library = dropping its TUM file in.
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from trajmath import (Trajectory, ate, bridged, coverage, interval_errors, path_length, read_segmented_tum,  # noqa: E402
                      read_tum, rpe)


def timing(path):
    try:
        v = np.loadtxt(path, comments='#', delimiter=',', ndmin=1)
    except (OSError, ValueError):
        return None, None
    v = np.asarray(v).reshape(-1)
    return (float(np.median(v)), float(np.percentile(v, 99))) if v.size else (None, None)


def tiers(r, segs, gt, bridge, max_gap_ns):
    for dt, tag in ((100_000_000, 'A01'), (1_000_000_000, 'A1')):
        e = interval_errors(segs, gt, dt, max_gap_ns=max_gap_ns)
        r[f'{tag}_coverage'], r[f'{tag}_trans_rms_mm'] = e['coverage'], e['trans_rms_m'] * 1000
        r[f'{tag}_rot_rms_deg'], r[f'{tag}_wrong_rate'] = e['rot_rms_deg'], e['wrong_rate']
    if bridge is not None:
        tb, share = bridged(segs, bridge, gt, max_gap_ns=max_gap_ns)
        r['B_ate_m'] = ate(tb, gt)[0]
        r['B_rpe10_pct'] = rpe(tb, gt, 10.0)[0]
        r['B_bridged_share'] = share


def score(mission_dir, segments, max_gap_ns):
    gt = read_tum(os.path.join(mission_dir, 'gt.tum'))
    bp = os.path.join(mission_dir, 'bridge.tum')
    bridge = read_tum(bp) if os.path.exists(bp) else None
    rows = []
    if bridge is not None:
        r = {'mission': os.path.basename(os.path.normpath(mission_dir)), 'method': 'bridge only',
             'poses': len(bridge), 'gt_path_m': path_length(gt)}
        tiers(r, [bridge], gt, None, max_gap_ns)
        r['B_ate_m'], r['B_rpe10_pct'], r['B_bridged_share'] = ate(bridge, gt)[0], rpe(bridge, gt, 10.0)[0], 1.0
        rows.append(r)
    for f in sorted(glob.glob(os.path.join(mission_dir, '*.tum'))):
        method = os.path.basename(f)[:-4]
        if method in ('gt', 'bridge'):
            continue
        segs = read_segmented_tum(f, max_gap_ns)
        est = Trajectory([t for s_ in segs for t in s_.t], [T for s_ in segs for T in s_.T])
        r = {'mission': os.path.basename(os.path.normpath(mission_dir)), 'method': method,
             'poses': len(est), 'gt_path_m': path_length(gt)}
        r['ate_rmse_m'], r['ate_mean_m'], r['ate_max_m'], r['ate_matched'], r['ate_rot_rmse_deg'] = ate(est, gt)
        for s in segments:
            t, rot, n, _, _ = rpe(est, gt, s)
            r[f'rpe{s:g}_trans_pct'], r[f'rpe{s:g}_rot_deg_per_m'], r[f'rpe{s:g}_segments'] = t, rot, n
        r['coverage'] = coverage(est, gt, max_gap_ns)
        r['segments'] = len(segs)
        tiers(r, segs, gt, bridge, max_gap_ns)
        r['t_med_ms'], r['t_p99_ms'] = timing(os.path.join(mission_dir, f'{method}.timing.csv'))
        extra = os.path.join(mission_dir, f'{method}.extra.json')
        if os.path.exists(extra):
            with open(extra) as fh:
                r['extra'] = json.load(fh)
            if r['t_med_ms'] is None:   # e.g. STRIDE: lo_replay summary.json timing fields
                r['t_med_ms'] = r['extra'].get('timing_median_ms')
                r['t_p99_ms'] = r['extra'].get('timing_p99_ms')
        rows.append(r)
    return rows


def fmt(v, f):
    return f.format(v) if isinstance(v, (int, float)) and v == v else '-'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root')
    ap.add_argument('--segments', type=float, nargs='+', default=[10.0, 50.0, 100.0])
    ap.add_argument('--max-gap', type=float, default=0.2, help='largest gap [s] still counted as covered')
    a = ap.parse_args()
    missions = sorted(d for d in glob.glob(os.path.join(a.root, '*')) if os.path.isfile(os.path.join(d, 'gt.tum')))
    if not missions:
        sys.exit(f'no ROOT/<mission>/gt.tum under {a.root}')
    rows = [r for m in missions for r in score(m, a.segments, int(a.max_gap * 1e9))]

    ta = ['mission', 'method', 'A cov 0.1s', 'A trans mm 0.1s', 'A rot ° 0.1s', 'A wrong 0.1s',
          'A trans mm 1s', 'A rot ° 1s', 'A wrong 1s', 'B ATE m', 'B RPE10 %', 'B bridged']
    tl = ['Tiers A (front end, own estimates only) and B (system, common bridge)', '',
          '| ' + ' | '.join(ta) + ' |', '|' + '---|' * len(ta)]
    for r in rows:
        tl.append('| ' + ' | '.join([r['mission'], r['method'], fmt(r.get('A01_coverage'), '{:.3f}'),
                  fmt(r.get('A01_trans_rms_mm'), '{:.1f}'), fmt(r.get('A01_rot_rms_deg'), '{:.3f}'),
                  fmt(r.get('A01_wrong_rate'), '{:.4f}'), fmt(r.get('A1_trans_rms_mm'), '{:.1f}'),
                  fmt(r.get('A1_rot_rms_deg'), '{:.3f}'), fmt(r.get('A1_wrong_rate'), '{:.4f}'),
                  fmt(r.get('B_ate_m'), '{:.3f}'), fmt(r.get('B_rpe10_pct'), '{:.3f}'),
                  fmt(r.get('B_bridged_share'), '{:.3f}')]) + ' |')
    tl += ['', 'Tier C (as published: raw trajectories)', '']
    rows_c = [r for r in rows if r['method'] != 'bridge only']
    seg = [f'{s:g}' for s in a.segments]
    head = (['mission', 'method', 'ATE m', 'ATE rot °'] + [f'RPE{s} %' for s in seg] +
            [f'RPE{s} °/m' for s in seg] + ['coverage', 't_med ms', 't_p99 ms'])
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
    for r in rows_c:
        cells = [r['mission'], r['method'], fmt(r['ate_rmse_m'], '{:.3f}'), fmt(r['ate_rot_rmse_deg'], '{:.2f}')]
        cells += [fmt(r[f'rpe{s}_trans_pct'], '{:.3f}') for s in seg]
        cells += [fmt(r[f'rpe{s}_rot_deg_per_m'], '{:.4f}') for s in seg]
        cells += [fmt(r['coverage'], '{:.3f}'), fmt(r['t_med_ms'], '{:.1f}'), fmt(r['t_p99_ms'], '{:.1f}')]
        lines.append('| ' + ' | '.join(cells) + ' |')
    methods = sorted({r['method'] for r in rows_c})
    lines += ['', '| method (mean of missions) | ATE m | ' + ' | '.join(f'RPE{s} %' for s in seg) + ' | coverage |',
              '|' + '---|' * (3 + len(seg))]
    for m in methods:
        rs = [r for r in rows_c if r['method'] == m]

        def mean(k, rs=rs):
            v = [r[k] for r in rs if isinstance(r.get(k), (int, float)) and r[k] == r[k]]
            return float(np.mean(v)) if v else float('nan')
        lines.append(f'| {m} ({len(rs)}) | {fmt(mean("ate_rmse_m"), "{:.3f}")} | ' +
                     ' | '.join(fmt(mean(f'rpe{s}_trans_pct'), '{:.3f}') for s in seg) +
                     f' | {fmt(mean("coverage"), "{:.3f}")} |')
    table = '\n'.join(tl + lines)
    with open(os.path.join(a.root, 'BENCH.md'), 'w') as f:
        f.write(table + '\n')
    with open(os.path.join(a.root, 'bench.json'), 'w') as f:
        json.dump(rows, f, indent=2)
    print(table)
    return 0


if __name__ == '__main__':
    sys.exit(main())
