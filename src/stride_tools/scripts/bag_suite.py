#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Replay and evaluate a set of bags, then write one table (SUITE.md).

  ros2 run stride_tools bag_suite.py OUT_DIR BAG [BAG ...] [--robot anymal_c] [--kappa 20]
        [--requests-from /estimator/odometry_keyframe | --requests-imu /livox/imu [--request-rate 10]]
        [--config FILE] [--start S] [--duration S] [--arrival bag|stamp] [--set name=value ...] [--keep]

A BAG may be a bag directory or a directory holding attempt_*/bag. For every bag:
lo_replay --out OUT_DIR/<name>, evaluate.py --json, and a row in OUT_DIR/SUITE.md and
OUT_DIR/suite.json. The output bags are deleted unless --keep (the summaries stay).
Runs are sequential so the timing columns are not distorted. Progress: one line per bag,
`[i/N] name  elapsed  real-time factor  ETA`, also written to OUT_DIR/progress.json (the ETA
scales the remaining bag durations by the real-time factor measured so far).
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import sys
import time

import yaml


def bag_dirs(paths):
    out = []
    for p in paths:
        if os.path.isfile(os.path.join(p, 'metadata.yaml')):
            out.append(p)
        else:
            out.extend(sorted(glob.glob(os.path.join(p, 'attempt_*', 'bag')),
                              key=lambda s: int(s.split('attempt_')[1].split('_')[0])))
    return out


def name_of(bag):
    parts = os.path.normpath(bag).split(os.sep)
    return '_'.join(parts[-3:-1]) if parts[-1] == 'bag' else parts[-1]


def bag_seconds(bag, start=0.0, duration=None):
    """Replayed seconds of a bag (metadata.yaml), clipped by --start/--duration."""
    try:
        with open(os.path.join(bag, 'metadata.yaml')) as f:
            info = yaml.safe_load(f)['rosbag2_bagfile_information']
        sec = info['duration']['nanoseconds'] * 1e-9
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return None
    sec = max(0.0, sec - start)
    return min(sec, duration) if duration else sec


def hms(s):
    s = int(round(s))
    return f'{s // 3600:d}:{s % 3600 // 60:02d}:{s % 60:02d}'


class Progress:
    """Per-bag progress with an ETA from the measured real-time factor."""

    def __init__(self, out, bags, secs):
        self.path = os.path.join(out, 'progress.json')
        self.bags, self.secs = bags, secs
        self.t0 = time.monotonic()
        self.done_bag_s, self.done_wall_s = 0.0, 0.0

    def report(self, i, name, state):
        elapsed = time.monotonic() - self.t0
        rtf = self.done_wall_s / self.done_bag_s if self.done_bag_s > 0 else None
        rest = sum(s for s in self.secs[i:] if s) if state == 'running' else sum(s for s in self.secs[i + 1:] if s)
        eta = rest * rtf if rtf is not None else None
        line = f'[{i + 1}/{len(self.bags)}] {state} {name}  elapsed {hms(elapsed)}'
        line += f'  rtf {rtf:.3f}' if rtf is not None else '  rtf -'
        line += f'  ETA {hms(eta)}' if eta is not None else '  ETA (after the first bag)'
        print(line, flush=True)
        with open(self.path + '.tmp', 'w') as f:
            json.dump({'index': i + 1, 'total': len(self.bags), 'bag': name, 'state': state,
                       'elapsed_s': round(elapsed, 1), 'real_time_factor': rtf,
                       'eta_s': None if eta is None else round(eta, 1),
                       'updated': time.strftime('%Y-%m-%dT%H:%M:%S')}, f)
        os.replace(self.path + '.tmp', self.path)

    def finished(self, i, wall_s):
        if self.secs[i]:
            self.done_bag_s += self.secs[i]
            self.done_wall_s += wall_s


def tool(name):
    prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'stride_tools'], capture_output=True, text=True,
                            check=True).stdout.strip()
    return os.path.join(prefix, 'lib', 'stride_tools', name)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--robot', default='anymal_c')
    ap.add_argument('--kappa', type=float, default=20.0, help='kappa of the config (for the suggestion)')
    ap.add_argument('--requests-from', default='/estimator/odometry_keyframe')
    ap.add_argument('--requests-imu', default=None,
                    help='no backend requests in the bag: request at --request-rate on this IMU topic\'s stamps')
    ap.add_argument('--request-rate', type=float, default=10.0)
    ap.add_argument('--config', default=None, help='robot config file (lo_replay --config)')
    ap.add_argument('--start', type=float, default=0.0, help='skip the first S seconds of each bag')
    ap.add_argument('--duration', type=float, default=None, help='replay at most S seconds per bag')
    ap.add_argument('--request-latency', type=float, default=0.005,
                    help='requests arrive at stamp + this (a backend publishing NodeRequest at node '
                         'creation); < 0: at their bag receive time')
    ap.add_argument('--arrival', choices=['bag', 'stamp'], default='bag',
                    help='lo_replay --arrival: stamp for bags logged at the scan start stamp')
    ap.add_argument('--gt', default='/sim/raw/odom', help='ground truth topic')
    ap.add_argument('--set', action='append', default=[])
    ap.add_argument('--keep', action='store_true')
    ap.add_argument('--scan-log', action='store_true',
                    help='lo_replay --scan-log OUT/<bag>.scans.csv (per-scan timing + long-map decision)')
    ap.add_argument('--sigma-terms', action='store_true',
                    help='lo_replay --sigma-terms OUT/<bag>.sigma.bin (covariance terms, calibration)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    replay, evaluate = tool('lo_replay'), tool('evaluate.py')
    rows = []
    bags = bag_dirs(a.bags)
    prog = Progress(a.out, bags, [bag_seconds(b, a.start, a.duration) for b in bags])
    for i, bag in enumerate(bags):
        name = name_of(bag)
        out = os.path.join(a.out, name)
        cmd = [replay, '--bag', bag, '--robot', a.robot, '--out', out, '--gt', a.gt]
        if a.requests_imu:
            cmd += ['--requests-imu', a.requests_imu, '--request-rate', str(a.request_rate)]
        else:
            cmd += ['--requests-from', a.requests_from, '--request-latency', str(a.request_latency)]
        if a.config:
            cmd += ['--config', a.config]
        if a.arrival != 'bag':
            cmd += ['--arrival', a.arrival]
        if a.start:
            cmd += ['--start', str(a.start)]
        if a.duration:
            cmd += ['--duration', str(a.duration)]
        for kv in a.set:
            cmd += ['--set', kv]
        if a.scan_log:
            cmd += ['--scan-log', os.path.join(a.out, name + '.scans.csv')]
        if a.sigma_terms:
            cmd += ['--sigma-terms', os.path.join(a.out, name + '.sigma.bin')]
        print(f'== {name}', flush=True)
        prog.report(i, name, 'running')
        t_bag = time.monotonic()
        rp = subprocess.run(cmd, capture_output=True, text=True)
        print(rp.stdout.strip().splitlines()[-1] if rp.stdout.strip() else rp.stderr[-500:], flush=True)
        if rp.returncode != 0:
            rows.append({'bag': name, 'error': rp.stderr[-300:]})
            prog.finished(i, time.monotonic() - t_bag)
            prog.report(i, name, 'failed')
            continue
        with open(os.path.join(out, 'summary.json')) as f:
            summ = json.load(f)
        js = os.path.join(a.out, f'{name}.eval.json')
        ev = subprocess.run([sys.executable, evaluate, out, '--gt', a.gt, '--kappa', str(a.kappa), '--json', js],
                            capture_output=True, text=True)
        print(ev.stdout.strip(), flush=True)
        met = {}
        if os.path.exists(js):
            with open(js) as f:
                met = json.load(f)
        shutil.copy(os.path.join(out, 'summary.json'), os.path.join(a.out, f'{name}.summary.json'))
        if not a.keep:
            shutil.rmtree(out, ignore_errors=True)
        rows.append({'bag': name, **summ, **met})
        prog.finished(i, time.monotonic() - t_bag)
        prog.report(i, name, 'done')

    with open(os.path.join(a.out, 'suite.json'), 'w') as f:
        json.dump(rows, f, indent=2)
    ok = [r for r in rows if 'error' not in r and 'rpe_trans_pct' in r]

    def col(r, k, fmt):
        v = r.get(k)
        return fmt.format(v) if isinstance(v, (int, float)) else '-'

    lines = ['| bag | path m | RPE % | median % | max % | deg/m | FAST-LIO % | FAST-LIO deg/m | NEES | '
             'false acc. | avail. | rejected | losts | t_med ms | t_p99 ms |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        if 'error' in r:
            lines.append(f"| {r['bag']} | replay failed | | | | | | | | | | | | | |")
            continue
        lines.append(' | '.join([
            f"| {r['bag']}", col(r, 'path_length_m', '{:.0f}'), col(r, 'rpe_trans_pct', '{:.3f}'),
            col(r, 'rpe_trans_median_pct', '{:.3f}'), col(r, 'rpe_trans_max_pct', '{:.2f}'),
            col(r, 'rpe_rot_deg_per_m', '{:.4f}'), col(r, 'fastlio_rpe_trans_pct', '{:.3f}'),
            col(r, 'fastlio_rpe_rot_deg_per_m', '{:.4f}'), col(r, 'mean_nees', '{:.2f}'),
            col(r, 'false_accepts', '{:d}'), col(r, 'availability', '{:.3f}'), col(r, 'rejected', '{:d}'),
            col(r, 'losts', '{:d}'), col(r, 'timing_median_ms', '{:.1f}'),
            col(r, 'timing_p99_ms', '{:.1f}')]) + ' |')
    if ok:
        def mean(k):
            v = [r[k] for r in ok if isinstance(r.get(k), (int, float))]
            return sum(v) / len(v) if v else float('nan')
        fa = sum(int(r.get('false_accepts', 0)) for r in ok)
        lines.append(f"| **mean of {len(ok)}** | {mean('path_length_m'):.0f} | **{mean('rpe_trans_pct'):.3f}** | "
                     f"{mean('rpe_trans_median_pct'):.3f} | {max(r['rpe_trans_max_pct'] for r in ok):.2f} | "
                     f"**{mean('rpe_rot_deg_per_m'):.4f}** | {mean('fastlio_rpe_trans_pct'):.3f} | "
                     f"{mean('fastlio_rpe_rot_deg_per_m'):.4f} | **{mean('mean_nees'):.2f}** | **{fa}** | "
                     f"{mean('availability'):.3f} | | | {mean('timing_median_ms'):.1f} | "
                     f"{mean('timing_p99_ms'):.1f} |")
    table = '\n'.join(lines)
    with open(os.path.join(a.out, 'SUITE.md'), 'w') as f:
        f.write(table + '\n')
    print(table)
    return 0 if ok and all(int(r.get('false_accepts', 0)) == 0 for r in ok) else 1


if __name__ == '__main__':
    sys.exit(main())
