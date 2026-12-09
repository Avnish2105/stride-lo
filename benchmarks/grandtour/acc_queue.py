#!/usr/bin/env python3
"""Runs the accuracy screens of data/grandtour/lio/acc_plan.json one after another (LIO_REPORT §10.3).

  acc_queue.py [--only NAME ...]

For each run with status "queued": run_stride_variant.sh NAME - WORKERS "SETS" MISSIONS, then
acc_screen.py score (pass criteria of its "screen_id"), optionally the synthetic fault suite with the
same --set values (lo_synth_run suite: false accepts + degenerate recall become criteria), then the
run's output bags are deleted (scores, eval/summary JSON and scan logs stay). The plan file's run
status, "now" line, queue notes and log are updated as it goes, so pm_dashboard.py --plan shows it.
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIO = REPO / 'data/grandtour/lio'
PLAN = LIO / 'acc_plan.json'
SCREENS = LIO / 'acc/screens'


def load():
    return json.loads(PLAN.read_text())


def save(p):
    tmp = PLAN.with_suffix('.tmp')
    tmp.write_text(json.dumps(p, indent=1))
    tmp.replace(PLAN)


def update(fn):
    p = load()
    fn(p)
    save(p)


def log(text):
    update(lambda p: p.setdefault('log', []).append(time.strftime('%H:%M ') + text))
    print(time.strftime('%H:%M ') + text, flush=True)


def set_run(name, **kw):
    def f(p):
        for r in p['runs']:
            if r['name'] == name:
                r.update(kw)
    update(f)


def set_queue(qid, **kw):
    def f(p):
        for q in p.get('queue', []):
            if q.get('id') == qid:
                q.update(kw)
    update(f)


def synth_suite(sets):
    """Fault suite with the run's overrides: returns (false accepts, {scene: recall})."""
    exe = REPO / 'install/lo_synth/bin/lo_synth_run'
    args = [str(exe), 'suite']
    for kv in [x for x in sets.split(';') if x]:
        args += ['--set', kv]
    out = subprocess.run(['timeout', '1800'] + args, capture_output=True, text=True).stdout
    hits = re.findall(r'false_accepts=(\d+)', out)          # RunMetrics::summary(), one per scene
    fa = sum(int(x) for x in hits) if hits else None
    rec = {}
    scene = None
    for line in out.splitlines():
        m = re.match(r'^(\S+)\s{2,}', line)
        if m:
            scene = m.group(1)
        m = re.search(r'degenerate recall: \d+/\d+ = ([0-9.]+)', line)
        if m and scene:
            rec[scene] = float(m.group(1))
    (SCREENS / 'synth_last.txt').write_text(out)
    return fa, rec, out


def run_one(r):
    name, sets, ms = r['name'], r.get('sets', ''), r['missions']
    set_run(name, status='running')
    update(lambda p: p.__setitem__('now', f'Running {r.get("label", name)} on {len(ms)} missions'))
    if r.get('queue_id'):
        set_queue(r['queue_id'], status='running')
    log(f'{name}: start ({len(ms)} missions, --set {sets or "none"})')
    t0 = time.time()
    cmd = ['bash', 'benchmarks/grandtour/run_stride_variant.sh', name, '-', str(r.get('workers', 3)), sets] + ms
    rc = subprocess.run(cmd, cwd=REPO).returncode
    log(f'{name}: replays done in {(time.time() - t0) / 60:.0f} min (rc {rc})')
    sc = ['python3', 'benchmarks/grandtour/acc_screen.py', 'score', name, '--base', r.get('base', 'acc0'),
          '--screen', r.get('screen_id', ''), '--missions'] + ms
    subprocess.run(sc, cwd=REPO, check=False)
    doc_p = SCREENS / f'{name}.json'
    if r.get('synth') and doc_p.exists():
        log(f'{name}: synthetic fault suite with the same --set')
        fa, rec, _ = synth_suite(sets)
        doc = json.loads(doc_p.read_text())
        doc['criteria'].append({'text': 'fault suite: 0 false accepts', 'ok': None if fa is None else fa == 0,
                                'value': 'no output' if fa is None else str(fa)})
        low = {k: v for k, v in rec.items() if v <= 0.9}
        doc['criteria'].append({'text': 'fault suite: degenerate recall > 0.9', 'ok': not low and bool(rec),
                                'value': ', '.join(f'{k} {v:.2f}' for k, v in rec.items()) or 'n/a'})
        doc['synth'] = {'false_accepts': fa, 'recall': rec}
        doc_p.write_text(json.dumps(doc, indent=1))
    # free disk: delete the output bags, keep the JSON / CSV
    freed = 0
    for m in ms:
        b = LIO / f'stride_{name}' / f'{m}.d' / m
        if b.is_dir():
            freed += sum(f.stat().st_size for f in b.rglob('*') if f.is_file())
            shutil.rmtree(b)
    crit = json.loads(doc_p.read_text()).get('criteria', []) if doc_p.exists() else []
    npass = sum(1 for c in crit if c['ok'])
    verdict = f'{npass}/{len(crit)} criteria pass' if crit else 'no score'
    set_run(name, status='done' if rc == 0 else 'failed', note=verdict)
    if r.get('queue_id'):
        set_queue(r['queue_id'], status='done', note=verdict)
    log(f'{name}: scored, {verdict}; freed {freed / 1e9:.1f} GB of bags; disk free {shutil.disk_usage(REPO).free / 1e9:.0f} GB')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', nargs='*', default=None)
    a = ap.parse_args()
    for r in load()['runs']:
        if r.get('status') != 'queued' or (a.only and r['name'] not in a.only):
            continue
        if shutil.disk_usage(REPO).free < 15e9:
            log('stopped: less than 15 GB free')
            sys.exit(1)
        run_one(r)
    update(lambda p: p.__setitem__('now', 'Queue finished: read the screen panels, then decide the 31-mission gate arms'))
    log('queue finished')


if __name__ == '__main__':
    main()
