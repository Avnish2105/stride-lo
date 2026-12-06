#!/usr/bin/env python3
"""lio_sweep.py SET POINT... : sweep lo_lio_example (lio_offline) parameters on GrandTour missions.

A POINT is NAME=ARGS, e.g. 'a3g03=--acc-noise 3 --gyro-noise 0.03'. SET = tuning | heldout | clean
(the I45 split of the 31 clean-GT missions). Env STRIDE_RUN picks the STRIDE output (default stride).
Per point: data/grandtour/lio/sweep/<STRIDE_RUN>/<NAME>/<m>/{gt,bridge}.tum (symlinks) + stride_lio*.tum,
scored with benchmark.score (tiers A/B/C). Writes sweep/<STRIDE_RUN>/SWEEP.md (medians per point,
paired with the STRIDE factor chain and fastlio2 on the same missions) and sweep.json.
Progress to the LIO dashboard: --phase ID.
"""
import argparse
import json
import os
import shlex
import statistics
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor
from pathlib import Path

R = Path(__file__).resolve().parents[2]
G = R / 'data/grandtour'
sys.path.insert(0, str(R / 'src/lo_tools/scripts'))
from benchmark import score  # noqa: E402

HELD_OUT = ['ARC-2', 'ARC-3', 'EIG-1', 'HEAP-1', 'SNOW-2', 'SPX-2']
PROG = [sys.executable, str(R / 'benchmarks/grandtour/lio_progress.py')]


def clean_missions():
    hat = json.loads((G / 'three_hat.json').read_text())
    return sorted(n for n, v in hat.items() if v['gt_mm'] < 5.0 and n != 'ICE-1' and (G / 'bench_v2' / n).is_dir())


def mission_set(which):
    c = clean_missions()
    return {'tuning': [m for m in c if m not in HELD_OUT], 'heldout': [m for m in c if m in HELD_OUT], 'clean': c}[which]


def run_one(job):
    name, args, m, root = job
    d = root / name / m
    d.mkdir(parents=True, exist_ok=True)
    for f in ('gt', 'bridge'):
        link = d / f'{f}.tum'
        if not link.exists():
            link.symlink_to(G / 'bench' / m / f'{f}.tum')
    t0 = time.time()
    if not (d / 'stride_lio.tum').exists():
        env = dict(os.environ, METHOD='stride_lio', OUT_ROOT=str(root / name))
        subprocess.run([str(R / 'benchmarks/grandtour/run_lio.sh'), m] + shlex.split(args), env=env,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return name, m, time.time() - t0


def score_one(d):
    try:
        return [r for r in score(str(d), [10.0, 100.0], int(0.2e9)) if r['method'] != 'bridge only']
    except Exception as e:  # noqa: BLE001
        return [{'mission': d.name, 'error': str(e)}]


def med(v):
    v = [x for x in v if isinstance(x, (int, float)) and x == x]
    return statistics.median(v) if v else float('nan')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('set', choices=['tuning', 'heldout', 'clean'])
    ap.add_argument('points', nargs='+')
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--phase', default='')
    a = ap.parse_args()
    run = os.environ.get('STRIDE_RUN', 'stride')
    root = G / 'lio/sweep' / run
    ms = mission_set(a.set)
    pts = [p.split('=', 1) if '=' in p else (p, '') for p in a.points]
    jobs = [(n, args, m, root) for n, args in pts for m in ms]
    if a.phase:
        subprocess.run(PROG + ['start', a.phase, '--total', str(len(jobs)), '--workers', str(a.workers)])
    with ThreadPoolExecutor(a.workers) as ex:
        for name, m, s in ex.map(run_one, jobs):
            if a.phase:
                subprocess.run(PROG + ['tick', a.phase, '--seconds', f'{s:.1f}'])
    # reference methods (STRIDE factor chain + debug odom of this run, fastlio2) on the same missions
    ref = root / '_ref'
    for m in ms:
        d = ref / m
        d.mkdir(parents=True, exist_ok=True)
        srcs = {'gt': G / 'bench' / m / 'gt.tum', 'bridge': G / 'bench' / m / 'bridge.tum',
                'fastlio2': G / 'bench' / m / 'fastlio2.tum'}
        sfx = '' if run == 'stride' else run[len('stride'):]
        srcs[f'stride{sfx}'] = G / 'bench_v2' / m / f'stride{sfx}.tum'
        srcs[f'stride{sfx}_debug_odom'] = G / 'bench_v2' / m / f'stride{sfx}_debug_odom.tum'
        for k, src in srcs.items():
            if src.exists() and not (d / f'{k}.tum').exists():
                (d / f'{k}.tum').symlink_to(src)
    dirs = [root / n / m for n, _ in pts for m in ms] + [ref / m for m in ms]
    # score() names methods by file; label each row with its point (directory) instead
    by, labelled = {}, []
    with ProcessPoolExecutor(a.workers) as ex:
        for d, rs in zip(dirs, ex.map(score_one, dirs)):
            pt = d.parent.name
            for r in rs:
                if 'error' in r:
                    continue
                r['point'] = r['method'] if pt == '_ref' else f"{pt}:{r['method']}"
                labelled.append(r)
    for r in labelled:
        by.setdefault(r['point'], []).append(r)
    keys = [('ate_rmse_m', 'C ATE m', '{:.3f}'), ('B_ate_m', 'B ATE m', '{:.3f}'),
            ('A01_trans_rms_mm', 'A 0.1s mm', '{:.1f}'), ('A1_trans_rms_mm', 'A 1s mm', '{:.1f}'),
            ('A01_rot_rms_deg', 'A 0.1s °', '{:.3f}'), ('rpe100_trans_pct', 'RPE100 %', '{:.2f}'),
            ('coverage', 'coverage', '{:.3f}')]
    fl = {r['mission']: r for r in by.get('fastlio2', [])}
    L = [f'# lio_sweep {a.set} ({len(ms)} missions), STRIDE run: {run}   {time.strftime("%H:%M:%S")}', '',
         '| point | n | ' + ' | '.join(k[1] for k in keys) + ' | C wins vs fastlio2 | max C ATE m |',
         '|---|---|' + '---|' * (len(keys) + 2)]
    for p in sorted(by):
        rs = by[p]
        wins = sum(1 for r in rs if r['mission'] in fl and (r.get('ate_rmse_m') or 1e9) < (fl[r['mission']].get('ate_rmse_m') or 1e9))
        mx = max((r.get('ate_rmse_m') or 0) for r in rs)
        L.append(f'| {p} | {len(rs)} | ' + ' | '.join(f.format(med([r.get(k) for r in rs])) for k, _, f in keys) +
                 f' | {wins}/{len(rs)} | {mx:.2f} |')
    L += ['', 'Points:'] + [f'- {n}: `{args}`' for n, args in pts]
    tag = f'{a.set}'
    (root / f'SWEEP_{tag}.md').write_text('\n'.join(L) + '\n')
    (root / f'sweep_{tag}.json').write_text(json.dumps(labelled, indent=1, default=str))
    print('\n'.join(L))
    if a.phase:
        subprocess.run(PROG + ['note', a.phase, f'{a.set}: {len(pts)} points scored -> lio/sweep/{run}/SWEEP_{tag}.md'])


if __name__ == '__main__':
    main()
