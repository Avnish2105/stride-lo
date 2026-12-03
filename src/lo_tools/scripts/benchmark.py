#!/usr/bin/env python3
"""Library-neutral odometry benchmark on TUM trajectories (no ROS needed).

  benchmark.py ROOT [--segments 10 50 100] [--max-gap 0.2]

ROOT holds one directory per mission:
  ROOT/<mission>/gt.tum                 ground truth, base frame (TUM: t x y z qx qy qz qw)
  ROOT/<mission>/<method>.tum           any method's trajectory, same base frame
  ROOT/<mission>/<method>.timing.csv    optional: per-scan processing time [ms], one per line
  ROOT/<mission>/<method>.extra.json    optional: method-specific metrics (STRIDE: NEES, false accepts;
                                        timing_median_ms / timing_p99_ms when there is no timing.csv)

Metrics per (mission, method): ATE RMSE after a rigid (SE3, no scale) Umeyama alignment,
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
from trajmath import ate, coverage, path_length, read_tum, rpe  # noqa: E402


def timing(path):
    try:
        v = np.loadtxt(path, comments='#', delimiter=',', ndmin=1)
    except (OSError, ValueError):
        return None, None
    v = np.asarray(v).reshape(-1)
    return (float(np.median(v)), float(np.percentile(v, 99))) if v.size else (None, None)


def score(mission_dir, segments, max_gap_ns):
    gt = read_tum(os.path.join(mission_dir, 'gt.tum'))
    rows = []
    for f in sorted(glob.glob(os.path.join(mission_dir, '*.tum'))):
        method = os.path.basename(f)[:-4]
        if method == 'gt':
            continue
        est = read_tum(f)
        r = {'mission': os.path.basename(os.path.normpath(mission_dir)), 'method': method,
             'poses': len(est), 'gt_path_m': path_length(gt)}
        r['ate_rmse_m'], r['ate_mean_m'], r['ate_max_m'], r['ate_matched'], r['ate_rot_rmse_deg'] = ate(est, gt)
        for s in segments:
            t, rot, n, _, _ = rpe(est, gt, s)
            r[f'rpe{s:g}_trans_pct'], r[f'rpe{s:g}_rot_deg_per_m'], r[f'rpe{s:g}_segments'] = t, rot, n
        r['coverage'] = coverage(est, gt, max_gap_ns)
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

    seg = [f'{s:g}' for s in a.segments]
    head = (['mission', 'method', 'ATE m', 'ATE rot °'] + [f'RPE{s} %' for s in seg] +
            [f'RPE{s} °/m' for s in seg] + ['coverage', 't_med ms', 't_p99 ms'])
    lines = ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)]
    for r in rows:
        cells = [r['mission'], r['method'], fmt(r['ate_rmse_m'], '{:.3f}'), fmt(r['ate_rot_rmse_deg'], '{:.2f}')]
        cells += [fmt(r[f'rpe{s}_trans_pct'], '{:.3f}') for s in seg]
        cells += [fmt(r[f'rpe{s}_rot_deg_per_m'], '{:.4f}') for s in seg]
        cells += [fmt(r['coverage'], '{:.3f}'), fmt(r['t_med_ms'], '{:.1f}'), fmt(r['t_p99_ms'], '{:.1f}')]
        lines.append('| ' + ' | '.join(cells) + ' |')
    methods = sorted({r['method'] for r in rows})
    lines += ['', '| method (mean of missions) | ATE m | ' + ' | '.join(f'RPE{s} %' for s in seg) + ' | coverage |',
              '|' + '---|' * (3 + len(seg))]
    for m in methods:
        rs = [r for r in rows if r['method'] == m]

        def mean(k, rs=rs):
            v = [r[k] for r in rs if isinstance(r.get(k), (int, float)) and r[k] == r[k]]
            return float(np.mean(v)) if v else float('nan')
        lines.append(f'| {m} ({len(rs)}) | {fmt(mean("ate_rmse_m"), "{:.3f}")} | ' +
                     ' | '.join(fmt(mean(f'rpe{s}_trans_pct'), '{:.3f}') for s in seg) +
                     f' | {fmt(mean("coverage"), "{:.3f}")} |')
    table = '\n'.join(lines)
    with open(os.path.join(a.root, 'BENCH.md'), 'w') as f:
        f.write(table + '\n')
    with open(os.path.join(a.root, 'bench.json'), 'w') as f:
        json.dump(rows, f, indent=2)
    print(table)
    return 0


if __name__ == '__main__':
    sys.exit(main())
