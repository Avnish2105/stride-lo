#!/usr/bin/env python3
"""bench_summary_v2.py ROOT [--methods a,b] : medians over the clean-GT missions of ROOT/bench.json
(benchmark.py output) -> ROOT/SUMMARY.md. Like data/grandtour/tools/bench_summary.py but for any root
and with tier C (raw trajectory: ATE, RPE, coverage), the fair tier for methods with full coverage
(FAST-LIO2, the LIO backend). Clean = three_hat.json GT noise < 5 mm, ICE-1 out (estimator froze).
Diverged = tier-B ATE > 10 m (or tier-C ATE > 10 m for methods without tier B).
--missions-from METHOD: only missions where METHOD exists (paired comparison while runs are partial).
"""
import argparse
import json
from pathlib import Path

import numpy as np

G = Path(__file__).resolve().parents[2] / 'data/grandtour'
K = [('A01_coverage', 'A cov 0.1 s', '{:.3f}'), ('A01_trans_rms_mm', 'A trans 0.1 s [mm]', '{:.1f}'),
     ('A01_rot_rms_deg', 'A rot 0.1 s [°]', '{:.3f}'), ('A1_trans_rms_mm', 'A trans 1 s [mm]', '{:.1f}'),
     ('A1_wrong_rate', 'A wrong 1 s', '{:.4f}'), ('B_ate_m', 'B ATE [m]', '{:.3f}'),
     ('ate_rmse_m', 'C ATE [m]', '{:.3f}'), ('ate_rot_rmse_deg', 'C ATE rot [°]', '{:.2f}'),
     ('rpe10_trans_pct', 'C RPE10 [%]', '{:.2f}'), ('rpe100_trans_pct', 'C RPE100 [%]', '{:.2f}'),
     ('coverage', 'C coverage', '{:.3f}')]
ORDER = ['stride', 'stride_debug_odom', 'stride_lio', 'stride_lio_smoothed', 'stride_lio_legs',
         'stride_lio_legs_smoothed', 'fastlio2', 'kiss_icp_r20', 'kiss_icp', 'bridge only']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root')
    ap.add_argument('--methods', default='')
    ap.add_argument('--missions-from', default='')
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    root = Path(a.root)
    rows = json.load(open(root / 'bench.json'))
    hat = json.load(open(G / 'three_hat.json'))
    bad = {n for n, v in hat.items() if v['gt_mm'] >= 5.0} | {'ICE-1'}
    missions = sorted({r['mission'] for r in rows})
    clean = [m for m in missions if m not in bad]
    if a.missions_from:
        clean = [m for m in clean if any(r['mission'] == m and r['method'] == a.missions_from for r in rows)]
    want = set(a.methods.split(',')) if a.methods else None
    by = {}
    for r in rows:
        if r['mission'] in clean and (want is None or r['method'] in want or r['method'] == 'bridge only'):
            by.setdefault(r['method'], []).append(r)
    L = [f'# GrandTour summary: {root.name}, {len(clean)} clean-GT missions', '',
         'Medians over missions. A: own estimates only. B: gaps filled with the robot estimator. '
         'C: raw trajectory (rigid SE3 Umeyama ATE, no scale). Diverged: B (or C) ATE > 10 m.', '',
         '| method | n | ' + ' | '.join(k[1] for k in K) + ' | diverged |', '|---|---|' + '---|' * (len(K) + 1)]
    for m in sorted(by, key=lambda x: (ORDER.index(x) if x in ORDER else 50, x)):
        rs = by[m]
        cells = []
        for k, _, f in K:
            v = [r[k] for r in rs if isinstance(r.get(k), (int, float)) and np.isfinite(r[k])]
            cells.append(f.format(np.median(v)) if v else '-')
        div = sum(1 for r in rs if (r.get('B_ate_m') or r.get('ate_rmse_m') or 0) > 10)
        L.append(f'| {m} | {len(rs)} | ' + ' | '.join(cells) + f' | {div} |')
    # paired wins against fastlio2 on C ATE and B ATE
    L += ['', '## Per-mission wins against fastlio2 (lower ATE)', '']
    fl = {r['mission']: r for r in by.get('fastlio2', [])}
    for m in sorted(by, key=lambda x: (ORDER.index(x) if x in ORDER else 50, x)):
        if m in ('fastlio2', 'bridge only'):
            continue
        wc = wb = n = 0
        for r in by[m]:
            f = fl.get(r['mission'])
            if not f:
                continue
            n += 1
            wc += (r.get('ate_rmse_m') or 1e9) < (f.get('ate_rmse_m') or 1e9)
            wb += (r.get('B_ate_m') or 1e9) < (f.get('B_ate_m') or 1e9)
        L.append(f'- {m}: C ATE {wc}/{n}, B ATE {wb}/{n}')
    out = Path(a.out) if a.out else root / 'SUMMARY.md'
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
