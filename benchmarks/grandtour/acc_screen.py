#!/usr/bin/env python3
"""Accuracy screens (LIO_REPORT §10.3): score a STRIDE variant against a baseline and FAST-LIO2.

  acc_screen.py score NAME [--base acc0] [--missions M ...]   -> data/grandtour/lio/acc/screens/NAME.json
  acc_screen.py show NAME                                     -> table on stdout

Inputs (written by run_stride_variant.sh): data/grandtour/bench_v2/<m>/stride_<NAME>{,_debug_odom}.tum and
data/grandtour/lio/stride_<NAME>/<m>.d/<m>.{eval,summary}.json. Per mission and method:
  ate        tier C ATE [m]: raw factor-chain trajectory, rigid SE3 alignment (as benchmark.py tier C)
  e01/e1/e10 median relative translation error over 0.1 / 1 / 10 s [mm] (debug odometry, body frame,
             constant body rotation calibrated from 1 s displacements so FAST-LIO2's IMU-frame body works)
  r120       median relative translation error over 120 s [m]
  scale10    median 10 s distance ratio - 1 [%] (windows with > 3 m GT motion)
  yaw30_p99, yaw120_med  frame-free yaw drift [deg]: body rotation increments expressed in GT's
             gravity frame, vertical component, accumulated (no world-frame alignment needed)
  slide      SBB-1 only: max horizontal error 172-200 s after aligning on 140-172 s [m]
plus from the run's own files: false accepts, mean NEES, per-direction NEES p95, availability,
LOSTs, p99 ms, output hash. Screen pass criteria (CRITERIA) are evaluated into the JSON.
"""
import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

REPO = Path(__file__).resolve().parents[2]
G = REPO / 'data/grandtour'
OUT = G / 'lio/acc/screens'
sys.path.insert(0, str(REPO / 'src/lo_tools/scripts'))
from trajmath import ate as tm_ate, read_tum as tm_read  # noqa: E402

FAST = 'fastlio2'


def load(p):
    if not os.path.exists(p):
        return None
    a = np.loadtxt(p, comments='#', usecols=range(8), ndmin=2)
    a = a[np.argsort(a[:, 0])]
    _, i = np.unique(a[:, 0], return_index=True)
    return a[i] if len(i) > 10 else None


def interp(g, t):
    m = (t >= g[0, 0]) & (t <= g[-1, 0])
    t = t[m]
    p = np.stack([np.interp(t, g[:, 0], g[:, k]) for k in (1, 2, 3)], 1)
    return m, p, Slerp(g[:, 0], Rot.from_quat(g[:, 4:8]))(t)


def rel(t, p, R, h, tol=0.02):
    j = np.searchsorted(t, t + h)
    ok = j < len(t)
    i = np.nonzero(ok)[0]
    j = j[ok]
    good = np.abs(t[j] - t[i] - h) < tol
    i, j = i[good], j[good]
    if len(i) == 0:
        return i, j, np.zeros((0, 3))
    return i, j, R[i].inv().apply(p[j] - p[i])


def relative(g, e):
    """Relative errors of trajectory e against GT g (both N x 8 TUM arrays)."""
    m, pg, Rg = interp(g, e[:, 0])
    e = e[m]
    if len(e) < 50:
        return {}
    t, pe, Re = e[:, 0], e[:, 1:4], Rot.from_quat(e[:, 4:8])
    i, j, de = rel(t, pe, Re, 1.0)
    if len(i) < 10:
        return {}
    dg = Rg[i].inv().apply(pg[j] - pg[i])
    C, _ = Rot.align_vectors(dg, de)            # constant body-frame rotation (frame conventions)
    out = {}
    for h, key, unit in ((0.1, 'e01', 1e3), (1.0, 'e1', 1e3), (10.0, 'e10', 1e3), (120.0, 'r120', 1.0)):
        i, j, de = rel(t, pe, Re, h, tol=0.02 if h < 10 else 0.2)
        if len(i) < 5:
            continue
        dg = Rg[i].inv().apply(pg[j] - pg[i])
        de = C.apply(de)
        out[key] = float(np.median(np.linalg.norm(de - dg, axis=1)) * unit)
        if h == 10.0:
            L = np.linalg.norm(dg, axis=1)
            big = L > 3.0
            if big.sum() >= 5:
                out['scale10'] = float((np.median(np.linalg.norm(de[big], axis=1) / L[big]) - 1) * 100)
    # frame-free yaw drift on a 10 Hz grid
    ts = np.arange(max(e[0, 0], g[0, 0]) + 0.1, min(e[-1, 0], g[-1, 0]) - 0.2, 0.1)
    if len(ts) > 1300:
        RS = Slerp(e[:, 0], Re)(ts)
        RG = Slerp(g[:, 0], Rot.from_quat(g[:, 4:8]))(ts)
        dS = (RS[:-1].inv() * RS[1:]).as_rotvec()
        dG = (RG[:-1].inv() * RG[1:]).as_rotvec()
        c = np.cumsum(np.degrees(RG[:-1].apply(dS)[:, 2] - RG[:-1].apply(dG)[:, 2]))
        for H, key, f in ((30, 'yaw30_p99', lambda x: np.percentile(x, 99)), (120, 'yaw120_med', np.median)):
            k = int(H / 0.1)
            if len(c) > k + 10:
                out[key] = float(f(np.abs(c[k:] - c[:-k])[::10]))
    return out


def slide(g, e, a0=140.0, a1=172.0, b1=200.0):
    t0 = g[0, 0]
    fa = t0 + np.arange(a0, a1, 0.1)
    fb = t0 + np.arange(a1, b1, 0.1)
    if e[0, 0] > fa[0] or e[-1, 0] < fb[-1]:
        return None
    P = lambda a, t: np.stack([np.interp(t, a[:, 0], a[:, k]) for k in (1, 2, 3)], 1)
    A, B = P(e, fa), P(g, fa)
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ma).T @ (B - mb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    E = (P(e, fb) - ma) @ R.T + mb - P(g, fb)
    return float(np.max(np.linalg.norm(E[:, :2], axis=1)))


def own_files(run, m):
    d = G / 'lio' / f'stride_{run}' / f'{m}.d'
    out = {}
    try:
        ev = json.loads((d / f'{m}.eval.json').read_text())
        out.update(fa=ev.get('false_accepts'), nees=ev.get('mean_nees'), avail=ev.get('availability'),
                   nees_dir_p95=ev.get('nees_dir_p95'), kappa=ev.get('kappa_suggested'))
    except (OSError, ValueError):
        pass
    try:
        su = json.loads((d / f'{m}.summary.json').read_text())
        out.update(losts=su.get('losts'), p99_ms=su.get('timing_p99_ms'), hash=su.get('output_hash'),
                   wall_s=su.get('wall_s'))
    except (OSError, ValueError):
        pass
    return out


def score_method(m, meth, gt):
    out = {}
    b = G / 'bench_v2' / m
    if meth == FAST:
        f, fo = b / 'fastlio2.tum', b / 'fastlio2.tum'
    else:
        f, fo = b / f'{meth}.tum', b / f'{meth}_debug_odom.tum'
    if f.exists():
        r = tm_ate(tm_read(str(f)), tm_read(str(b / 'gt.tum')))
        out['ate'] = r[0] if r[0] < 1000 else None
    if meth != FAST and fo.exists():
        r = tm_ate(tm_read(str(fo)), tm_read(str(b / 'gt.tum')))
        out['ate_dbg'] = r[0] if r[0] < 1000 else None   # continuous debug odometry: no chain restarts
    elif meth == FAST:
        out['ate_dbg'] = out.get('ate')
    e = load(fo)
    if e is not None:
        out.update(relative(gt, e))
        if m == 'SBB-1':
            out['slide'] = slide(gt, e)
    if meth != FAST:
        out.update(own_files(meth[len('stride_'):], m))
    return out


# Screen pass criteria (LIO_REPORT §10.3). Each: (text, function(result) -> (ok or None, value text)).
def _ratio(r, ms, key, meth='v', base='b'):
    vals = [(r[m][meth].get(key), r[m][base].get(key)) for m in ms if m in r]
    vals = [(a, c) for a, c in vals if a is not None and c not in (None, 0)]
    return vals


CUR_NAME = ''


def _attrib():
    p = G / 'lio/acc/fa_attrib.json'
    return json.loads(p.read_text()) if p.exists() else {}


def crit_common(r):
    out = []
    # the baseline's false accepts are known GT glitches (pm8 gate: 0 STRIDE-caused); a variant must not
    # add any per mission unless long_map_report.py fa attributed every extra one to a GT glitch
    # (data/grandtour/lio/acc/fa_attrib.json, filled from bit-identical reruns with bags kept)
    att = _attrib().get(CUR_NAME, {})
    new, glitch = [], []
    for m in r:
        fv, fb0 = r[m]['v'].get('fa') or 0, r[m]['b'].get('fa') or 0
        if fv > fb0:
            (glitch if att.get(m, 0) >= fv else new).append(f"{m} {fv}>{fb0}")
    ms = list(r)
    fa, fb = sum((r[m]['v'].get('fa') or 0) for m in ms), sum((r[m]['b'].get('fa') or 0) for m in ms)
    txt = ', '.join(new) or f'{fa} (baseline {fb})'
    if glitch:
        txt += '; GT glitch (attributed): ' + ', '.join(glitch)
    out.append(('no new STRIDE-caused false accepts vs baseline', not new, txt))
    lb = sum((r[m]['b'].get('losts') or 0) for m in r)
    lv = sum((r[m]['v'].get('losts') or 0) for m in r)
    out.append(('LOSTs not up', lv <= lb, f'{lv} vs {lb}'))
    worse = []
    for m in r:
        p, q = r[m]['v'].get('nees_dir_p95'), r[m]['b'].get('nees_dir_p95')
        if p and q and max(a / max(c, 1e-9) for a, c in zip(p, q)) > 1.25 and max(p) > 3.84:
            worse.append(m)
    out.append(('per-direction NEES p95 not worse (>25 % and above 3.84)', not worse, ', '.join(worse) or 'ok'))
    return out


def crit_s1(r):
    out = crit_common(r)
    ctl = [m for m in ('ROOT-1', 'SNOW-1', 'LEICA-1') if m in r]
    sh = [r[m]['v'].get('scale10', np.nan) - r[m]['b'].get('scale10', np.nan) for m in ctl]
    sh = [x for x in sh if x == x]
    if sh:
        med = float(np.median(sh))
        out.append(('no uniform scale shift on low-excess missions (median > -0.3 pp)', med > -0.3, f'{med:+.2f} pp'))
    for m in ('ARC-2', 'SPX-3'):
        if m in r and r[m]['v'].get('e01') and r[m]['b'].get('e01'):
            q = r[m]['v']['e01'] / r[m]['b']['e01']
            out.append((f'{m} 0.1 s error within +10 %', q <= 1.10, f'{q:.2f}x'))
    return out


def crit_scale(r, key='KAEB-1'):
    out = crit_common(r)
    if key in r and r[key]['v'].get('scale10') is not None:
        out.append((f'{key} scale excess falls', r[key]['v']['scale10'] < r[key]['b'].get('scale10', 9),
                    f"{r[key]['b'].get('scale10', float('nan')):+.2f} -> {r[key]['v']['scale10']:+.2f} %"))
    return out


def crit_s3(r):
    out = crit_scale(r)
    if 'ARC-2' in r:
        out.append(('ARC-2 still tracked (ATE not > 1.5x)', (r['ARC-2']['v'].get('ate') or 99) <= 1.5 * (r['ARC-2']['b'].get('ate') or 0),
                    f"{r['ARC-2']['b'].get('ate')} -> {r['ARC-2']['v'].get('ate')}"))
    return out


def crit_s5(r):
    out = crit_common(r)
    if 'SBB-1' in r and r['SBB-1']['v'].get('slide') is not None:
        s = r['SBB-1']['v']['slide']
        out.append(('SBB-1 slide 172-200 s < 0.2 m', s < 0.2, f"{r['SBB-1']['b'].get('slide', float('nan')):.2f} -> {s:.2f} m"))
    return out


def crit_gate(r):
    """G1 (LIO_REPORT §10.3) on all scored missions."""
    out = crit_common(r)
    lv = sum((r[m]['v'].get('losts') or 0) for m in r)
    out.append(('LOSTs <= 32 in total', lv <= 32, f'{lv}'))
    med = lambda k, x: float(np.median([r[m][x][k] for m in r if r[m][x].get(k) is not None]))
    a_v, a_b = med('ate', 'v'), med('ate', 'b')
    out.append(('median tier-C ATE <= 0.131 m (pm8)', a_v <= 0.131, f'{a_b:.3f} -> {a_v:.3f}'))
    q = [np.log(r[m]['v']['ate'] / r[m]['f']['ate']) for m in r if r[m]['v'].get('ate') and r[m]['f'].get('ate')]
    qb = [np.log(r[m]['b']['ate'] / r[m]['f']['ate']) for m in r if r[m]['b'].get('ate') and r[m]['f'].get('ate')]
    g, gb = float(np.exp(np.mean(q))), float(np.exp(np.mean(qb)))
    out.append(('geo-mean ATE vs FAST-LIO2 better than 1.09x', g < 1.09, f'{gb:.3f}x -> {g:.3f}x over {len(q)}'))
    wins = sum(1 for m in r if r[m]['v'].get('ate') and r[m]['f'].get('ate') and r[m]['v']['ate'] < r[m]['f']['ate'])
    out.append(('missions beating FAST-LIO2 (tier C)', None, f'{wins}/{len(q)}'))
    losers = ['KAEB-1', 'SBB-1', 'KAEB-3', 'ETH-1', 'HEAP-1', 'SNOW-3', 'HIL-1']
    worse = [f"{m} {r[m]['b']['ate']:.3f}->{r[m]['v']['ate']:.3f}" for m in r if m not in losers
             and r[m]['v'].get('ate') and r[m]['b'].get('ate') and r[m]['v']['ate'] > 1.10 * r[m]['b']['ate']]
    out.append(('no other mission worse by > 10 % (tier C)', not worse, ', '.join(worse) or 'none'))
    # the same on the continuous debug odometry: immune to the chain-restart artifact of tier C
    d_v, d_b = med('ate_dbg', 'v'), med('ate_dbg', 'b')
    out.append(('median debug-odometry ATE not worse', d_v <= d_b, f'{d_b:.3f} -> {d_v:.3f}'))
    qd = [np.log(r[m]['v']['ate_dbg'] / r[m]['f']['ate']) for m in r if r[m]['v'].get('ate_dbg') and r[m]['f'].get('ate')]
    qdb = [np.log(r[m]['b']['ate_dbg'] / r[m]['f']['ate']) for m in r if r[m]['b'].get('ate_dbg') and r[m]['f'].get('ate')]
    out.append(('debug-odometry geo-mean vs FAST-LIO2', None,
                f'{float(np.exp(np.mean(qdb))):.3f}x -> {float(np.exp(np.mean(qd))):.3f}x over {len(qd)}'))
    wd = sum(1 for m in r if r[m]['v'].get('ate_dbg') and r[m]['f'].get('ate') and r[m]['v']['ate_dbg'] < r[m]['f']['ate'])
    out.append(('missions beating FAST-LIO2 (debug odometry)', None, f'{wd}/{len(qd)}'))
    worse = [f"{m} {r[m]['b']['ate_dbg']:.3f}->{r[m]['v']['ate_dbg']:.3f}" for m in r
             if r[m]['v'].get('ate_dbg') and r[m]['b'].get('ate_dbg') and r[m]['v']['ate_dbg'] > 1.10 * r[m]['b']['ate_dbg']]
    out.append(('no mission worse by > 10 % (debug odometry)', not worse, ', '.join(worse) or 'none'))
    e_v, e_b = med('e01', 'v'), med('e01', 'b')
    out.append(('median 0.1 s error not worse (+3 %)', e_v <= 1.03 * e_b, f'{e_b:.2f} -> {e_v:.2f} mm'))
    y_v, y_b = med('yaw30_p99', 'v'), med('yaw30_p99', 'b')
    out.append(('median 30 s yaw p99 not worse (+5 %)', y_v <= 1.05 * y_b, f'{y_b:.2f} -> {y_v:.2f}°'))
    p_v, p_b = max(r[m]['v'].get('p99_ms') or 0 for m in r), max(r[m]['b'].get('p99_ms') or 0 for m in r)
    out.append(('worst mission p99 ms x1.75 (Orin) < 200 ms', p_v * 1.75 < 200, f'{p_b:.0f} -> {p_v:.0f} ms (laptop)'))
    if 'SBB-1' in r and r['SBB-1']['v'].get('slide') is not None:
        out.append(('SBB-1 slide 172-200 s < 0.3 m', r['SBB-1']['v']['slide'] < 0.3, f"{r['SBB-1']['v']['slide']:.2f} m"))
    return out


CRITERIA = {'s1': crit_s1, 's2': crit_scale, 's3': crit_s3, 's4': crit_scale, 's5': crit_s5, 's6': crit_s5, 'gate': crit_gate}


def parse_synth(out):
    """lo_synth_run suite output -> {'false_accepts': total or None, 'recall': {scene: recall}}."""
    import re
    hits = re.findall(r'false_accepts=(\d+)', out)
    rec, scene = {}, None
    for line in out.splitlines():
        m = re.match(r'^(\S+)\s{2,}', line)
        if m:
            scene = m.group(1)
        m = re.search(r'degenerate recall: \d+/\d+ = ([0-9.]+)', line)
        if m and scene:
            rec[scene] = float(m.group(1))
    return {'false_accepts': sum(int(x) for x in hits) if hits else None, 'recall': rec}


def cmd_score(a):
    OUT.mkdir(parents=True, exist_ok=True)
    res = {}
    for m in a.missions:
        gt = load(G / 'bench_v2' / m / 'gt.tum')
        if gt is None:
            continue
        v = score_method(m, f'stride_{a.name}', gt)
        if not v.get('ate') and not v.get('e1'):
            continue                                        # not run (yet)
        res[m] = {'v': v, 'b': score_method(m, f'stride_{a.base}', gt), 'f': score_method(m, FAST, gt)}
    global CUR_NAME
    CUR_NAME = a.name
    crit = CRITERIA.get(a.screen, crit_common)(res) if res else []
    doc = {'name': a.name, 'base': a.base, 'screen': a.screen, 'missions': res,
           'criteria': [{'text': t, 'ok': None if ok is None else bool(ok), 'value': v} for t, ok, v in crit]}
    # fault-suite result: from --synth (a saved lo_synth_run suite output) or kept from the previous score
    prev = OUT / f'{a.name}.json'
    syn = parse_synth(Path(a.synth).read_text()) if a.synth else \
        (json.loads(prev.read_text()).get('synth') if prev.exists() else None)
    if syn:
        fa, rec = syn['false_accepts'], syn['recall']
        doc['criteria'].append({'text': 'fault suite: 0 false accepts', 'ok': None if fa is None else fa == 0,
                                'value': 'no output' if fa is None else str(fa)})
        low = {k: v for k, v in rec.items() if v <= 0.9}
        doc['criteria'].append({'text': 'fault suite: degenerate recall > 0.9', 'ok': not low and bool(rec),
                                'value': ', '.join(f'{k} {v:.2f}' for k, v in rec.items()) or 'n/a'})
        doc['synth'] = syn
    (OUT / f'{a.name}.json').write_text(json.dumps(doc, indent=1, default=float))
    show(doc)


def show(doc):
    keys = [('ate', 'ATE m', 3), ('e01', '0.1s mm', 1), ('e1', '1s mm', 1), ('e10', '10s mm', 1), ('r120', '120s m', 3),
            ('scale10', 'scale %', 2), ('yaw120_med', 'yaw120 °', 2), ('yaw30_p99', 'yaw30p99 °', 2), ('nees', 'NEES', 2),
            ('avail', 'avail', 3), ('fa', 'FA', 0), ('losts', 'LOST', 0), ('p99_ms', 'p99 ms', 0), ('slide', 'slide m', 2)]
    print(f"screen {doc['name']} vs {doc['base']}  (variant / base / FAST-LIO2)")
    for m, r in doc['missions'].items():
        cells = []
        for k, lab, n in keys:
            vals = [r[x].get(k) for x in 'vbf']
            if all(v is None for v in vals):
                continue
            cells.append(f"{lab} " + '/'.join('-' if v is None else f'{v:.{n}f}' for v in vals))
        print(f'{m:8s} ' + ' | '.join(cells))
    for c in doc['criteria']:
        print(f"  [{'PASS' if c['ok'] else 'FAIL' if c['ok'] is False else ' ?  '}] {c['text']}: {c['value']}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    s = sp.add_parser('score')
    s.add_argument('name')
    s.add_argument('--base', default='acc0')
    s.add_argument('--screen', default='', help='s1..s6: which pass criteria to evaluate')
    s.add_argument('--synth', default='', help='saved lo_synth_run suite output to add as criteria')
    s.add_argument('--missions', nargs='+', default=(G / 'lio/missions31.txt').read_text().split())
    s = sp.add_parser('show')
    s.add_argument('name')
    a = ap.parse_args()
    if a.cmd == 'score':
        cmd_score(a)
    else:
        show(json.loads((OUT / f'{a.name}.json').read_text()))


if __name__ == '__main__':
    main()
