#!/usr/bin/env python3
"""paired.py ROOT A B [--key ate_rmse_m] : per-mission paired comparison of method A vs B on the clean-GT
missions of ROOT/bench.json (A better = lower). Missions where either method diverged (> 10 m) are
reported separately and left out of the median ratio."""
import json, sys
from pathlib import Path
import numpy as np
G = Path(__file__).resolve().parents[2] / 'data/grandtour'
root, A, B = sys.argv[1:4]
key = sys.argv[sys.argv.index('--key') + 1] if '--key' in sys.argv else 'ate_rmse_m'
hat = json.load(open(G / 'three_hat.json'))
bad = {n for n, v in hat.items() if v['gt_mm'] >= 5.0} | {'ICE-1'}
rows = json.load(open(Path(root) / 'bench.json'))
v = {}
for r in rows:
    if r['mission'] not in bad and r['method'] in (A, B) and isinstance(r.get(key), (int, float)):
        v.setdefault(r['mission'], {})[r['method']] = r[key]
pairs = [(m, x[A], x[B]) for m, x in sorted(v.items()) if A in x and B in x]
div = [(m, a, b) for m, a, b in pairs if a > 10 or b > 10]
ok = [(m, a, b) for m, a, b in pairs if a <= 10 and b <= 10]
ratio = np.array([a / b for _, a, b in ok])
wins = sum(a < b for _, a, b in ok)
print(f'{A} vs {B} on {key}: {len(ok)} missions, {A} better on {wins}; median ratio {np.median(ratio):.3f}, '
      f'geo-mean ratio {np.exp(np.mean(np.log(ratio))):.3f}, median diff {np.median([a - b for _, a, b in ok]):+.3f}')
if div:
    print('  diverged (>10 m), excluded: ' + ', '.join(f'{m} ({A} {a:.3g} / {B} {b:.3g})' for m, a, b in div))
