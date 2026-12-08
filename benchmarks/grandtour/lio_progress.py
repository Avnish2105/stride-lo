#!/usr/bin/env python3
"""Progress state for the GrandTour LIO session, read by lio_dashboard.py.

State: data/grandtour/lio/progress.json (phases with status, items, budgets, dependencies) and
data/grandtour/lio/progress.log (one line per event). Safe for concurrent writers (flock + atomic
replace). Commands:

  lio_progress.py init                       create the phase list (keeps an existing one)
  lio_progress.py start ID [--total N] [--workers K]
  lio_progress.py tick ID [--seconds S] [--msg TEXT]   one item done (S = that item's run time)
  lio_progress.py total ID N                  change the item count
  lio_progress.py done|fail|skip ID [--msg TEXT]
  lio_progress.py note ID TEXT                short status line shown next to the phase
  lio_progress.py budget ID MINUTES           re-plan a phase's budget
  lio_progress.py log TEXT
"""
import argparse
import fcntl
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(os.environ.get('LIO_DIR', Path(__file__).resolve().parents[2] / 'data/grandtour/lio'))
STATE = ROOT / 'progress.json'
LOG = ROOT / 'progress.log'
LOCK = ROOT / '.progress.lock'

# id, name, kind (compute: ETA from measured item times; code: from the budget), budget [min], deps
PHASES = [
    ('dash', 'Progress dashboard', 'code', 5, []),
    ('s0', 'STRIDE re-run, current grandtour config (40 GT missions)', 'compute', 20, ['dash']),
    ('s0b', 'Fresh bench root bench_v2 + benchmark.py', 'compute', 5, ['s0']),
    ('a1', 'GTSAM IMU+LiDAR backend: code + unit tests (agent A)', 'code', 120, ['dash']),
    ('b1', 'Diagnosis tool diagnose.py (agent B)', 'code', 60, ['dash']),
    ('d1', 'Diagnosis on fresh data + approach critique/selection', 'code', 30, ['s0b', 'b1']),
    ('a2', 'Backend offline on 2 missions + determinism', 'compute', 15, ['a1', 's0']),
    ('t1', 'Backend IMU-noise sweep (25 tuning missions)', 'compute', 30, ['a2']),
    ('t2', 'Backend held-out + all 32 + leg ablation + benchmark', 'compute', 15, ['t1']),
    ('a3', 'Live node + launch + README (agent A)', 'code', 40, ['a2']),
    ('f1', 'Opt-in front-end experiments (selected in d1)', 'compute', 45, ['d1', 't2']),
    ('z1', 'Full test suite, docs, report, commits', 'code', 45, ['f1', 't2', 'a3']),
]


class Locked:
    def __enter__(self):
        ROOT.mkdir(parents=True, exist_ok=True)
        self.f = open(LOCK, 'w')
        fcntl.flock(self.f, fcntl.LOCK_EX)
        return self

    def __exit__(self, *a):
        fcntl.flock(self.f, fcntl.LOCK_UN)
        self.f.close()


def load():
    try:
        return json.loads(STATE.read_text())
    except (OSError, ValueError):
        return None


def save(s):
    tmp = STATE.with_suffix('.tmp')
    tmp.write_text(json.dumps(s, indent=1))
    os.replace(tmp, STATE)


def log(text):
    with open(LOG, 'a') as f:
        f.write(f"{time.strftime('%H:%M:%S')} {text}\n")


def fresh():
    return {'started': time.time(),
            'phases': [{'id': i, 'name': n, 'kind': k, 'budget_min': b, 'deps': d, 'status': 'pending',
                        'started': None, 'finished': None, 'done': 0, 'total': None, 'workers': 1,
                        'item_s': [], 'note': ''} for i, n, k, b, d in PHASES]}


def phase(s, pid):
    for p in s['phases']:
        if p['id'] == pid:
            return p
    sys.exit(f'unknown phase {pid}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd')
    ap.add_argument('args', nargs='*')
    ap.add_argument('--total', type=int)
    ap.add_argument('--workers', type=int)
    ap.add_argument('--seconds', type=float)
    ap.add_argument('--msg', default='')
    a = ap.parse_args()
    with Locked():
        s = load()
        if a.cmd == 'init':
            if s is None:
                save(fresh())
                log('progress initialised')
            return
        if s is None:
            s = fresh()
        now = time.time()
        if a.cmd == 'log':
            log(' '.join(a.args))
            return
        p = phase(s, a.args[0])
        if a.cmd == 'start':
            p['status'], p['started'], p['finished'] = 'running', p['started'] or now, None
            if a.total is not None:
                p['total'] = a.total
            if a.workers:
                p['workers'] = a.workers
            log(f"[{p['id']}] started: {p['name']}" + (f" ({a.total} items)" if a.total else ''))
        elif a.cmd == 'tick':
            p['done'] += 1
            if p['status'] == 'pending':
                p['status'], p['started'] = 'running', now
            if a.seconds is not None:
                p['item_s'].append(a.seconds)
            if a.msg:
                log(f"[{p['id']}] {p['done']}/{p['total'] or '?'} {a.msg}")
        elif a.cmd == 'total':
            p['total'] = int(a.args[1])
        elif a.cmd in ('done', 'fail', 'skip'):
            p['status'] = {'done': 'done', 'fail': 'failed', 'skip': 'skipped'}[a.cmd]
            p['finished'] = now
            log(f"[{p['id']}] {p['status']}" + (f": {a.msg}" if a.msg else ''))
        elif a.cmd == 'note':
            p['note'] = ' '.join(a.args[1:])
        elif a.cmd == 'budget':
            p['budget_min'] = float(a.args[1])
            log(f"[{p['id']}] budget re-planned to {a.args[1]} min")
        else:
            sys.exit(f'unknown command {a.cmd}')
        save(s)


if __name__ == '__main__':
    main()
