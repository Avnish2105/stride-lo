#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Score trajectories against the RTK-SLAM dataset's surveyed checkpoints (benchmarks/rtk_slam).

  ros2 run stride_tools rtk_slam_eval.py BENCH_DIR --gt-dir EVAL/ground_truth
        [--import-baselines EVAL/trajectories]

BENCH_DIR/<seq>/<method>.tum (base-centre poses, any frame) is scored against
GT_DIR/<seq>.csv (`point_id,easting,northing,height,env,timestamp`, UTM 32N). The UTM grid scale
factor k is taken out of the GT easting/northing (k at the checkpoint centroid), so the GT is
metric and one rigid alignment (no scale) fits any odometry frame. --import-baselines copies the
dataset's shipped `<method>/<seq>/traj_offline.txt` files in as `<method>.tum`.
Optional `<method>.extra.json` (STRIDE: lo_replay summary.json) adds availability and LOSTs;
optional `<method>.timing.csv` (per-scan ms, e.g. from lo_replay --verbose) gives the timing.
Segment RMSE: one rigid fit per unbroken stretch of the estimate (split at dropouts), the
accuracy a backend gets when it bridges the gaps itself (STRIDE emits no factor across them).
Writes BENCH_DIR/BENCH.md and bench.json. ROS-free (numpy only).
"""
import argparse
import csv
import glob
import json
import math
import os
import shutil
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from benchmark import timing  # noqa: E402
from trajmath import checkpoint_ate, path_length, read_tum  # noqa: E402

UTM_K0, UTM_E0, R_EARTH = 0.9996, 500000.0, 6381000.0


def read_checkpoints(path):
    """GT CSV -> [(t_ns, xyz metric local, env)], UTM scale factor removed around the centroid."""
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            rows.append((int(round(float(r['timestamp']) * 1e9)),
                         np.array([float(r['easting']), float(r['northing']), float(r['height'])]),
                         r.get('env', 'outdoor')))
    c = np.mean([q for _, q, _ in rows], axis=0)
    k = UTM_K0 * (1.0 + (c[0] - UTM_E0) ** 2 / (2.0 * R_EARTH ** 2))
    s = np.array([1.0 / k, 1.0 / k, 1.0])
    return [(t, (q - c) * s, env) for t, q, env in rows]


def import_baselines(src, bench):
    for f in sorted(glob.glob(os.path.join(src, '*', '*', 'traj_offline.txt'))):
        method, seq = f.split(os.sep)[-3], f.split(os.sep)[-2]
        os.makedirs(os.path.join(bench, seq), exist_ok=True)
        shutil.copy(f, os.path.join(bench, seq, f'{method}.tum'))


def fmt(v, f):
    return f.format(v) if isinstance(v, (int, float)) and not (isinstance(v, float) and math.isnan(v)) else '-'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bench')
    ap.add_argument('--gt-dir', required=True)
    ap.add_argument('--import-baselines', default=None)
    ap.add_argument('--max-gap', type=float, default=2.5,
                    help='largest pose gap [s] interpolated over (the official tool takes the nearest pose '
                    'within 2 s; FAST-LIO-SAM ships keyframes up to 2.15 s apart)')
    a = ap.parse_args()
    if a.import_baselines:
        import_baselines(a.import_baselines, a.bench)
    rows = []
    for seq_dir in sorted(glob.glob(os.path.join(a.bench, '*', ''))):
        seq = os.path.basename(os.path.normpath(seq_dir))
        gt_csv = os.path.join(a.gt_dir, f'{seq}.csv')
        if not os.path.exists(gt_csv):
            continue
        pts = read_checkpoints(gt_csv)
        for f in sorted(glob.glob(os.path.join(seq_dir, '*.tum'))):
            method = os.path.basename(f)[:-4]
            est = read_tum(f)
            r = checkpoint_ate(est, pts, int(a.max_gap * 1e9))
            r.pop('errors', None)
            row = {'seq': seq, 'method': method, 'poses': len(est), 'path_m': path_length(est), **r}
            extra = os.path.join(seq_dir, f'{method}.extra.json')
            if os.path.exists(extra):
                with open(extra) as fh:
                    row['extra'] = json.load(fh)
            # per-scan times over the whole run beat lo_replay's summary (last timing_window scans)
            t_med, t_p99 = timing(os.path.join(seq_dir, f'{method}.timing.csv'))
            if t_med is not None:
                row.setdefault('extra', {}).update({'timing_median_ms': t_med, 'timing_p99_ms': t_p99})
            rows.append(row)
    with open(os.path.join(a.bench, 'bench.json'), 'w') as f:
        json.dump(rows, f, indent=2)
    envs = ['outdoor', 'transition', 'indoor']
    lines = ['| sequence | method | checkpoints | SE3 RMSE m | max m | ' + ' | '.join(f'{e} m' for e in envs) +
             ' | drift % | segment RMSE m (segments, breaks) | path m | avail. | LOSTs | t_med ms | t_p99 ms |',
             '|---|---|---|---|---|' + '---|' * len(envs) + '---|---|---|---|---|---|---|']
    for r in rows:
        x = r.get('extra', {})
        lines.append(' | '.join([
            f"| {r['seq']}", r['method'], f"{r['n']}/{r['n_total']}", fmt(r['rmse'], '{:.3f}'),
            fmt(r['max'], '{:.3f}'),
            *[fmt(r['per_env'].get(e, {}).get('rmse'), '{:.3f}') for e in envs],
            fmt(r['drift_pct'], '{:.2f}'),
            f"{fmt(r.get('seg_rmse'), '{:.3f}')} ({r.get('seg_count', 0)}, {r.get('breaks', 0)})",
            fmt(r['path_m'], '{:.0f}'), fmt(x.get('availability'), '{:.3f}'),
            fmt(x.get('losts'), '{:d}'), fmt(x.get('timing_median_ms'), '{:.1f}'),
            fmt(x.get('timing_p99_ms'), '{:.1f}')]) + ' |')
    table = '\n'.join(lines)
    with open(os.path.join(a.bench, 'BENCH.md'), 'w') as f:
        f.write(table + '\n')
    print(table)
    return 0


if __name__ == '__main__':
    sys.exit(main())
