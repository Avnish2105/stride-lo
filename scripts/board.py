#!/usr/bin/env python3
"""Live status board for long STRIDE work sessions (stdlib only).

State: data/status/board.json (gitignored), written by whoever runs the session:
  {"title": "...", "waiting": "" | "what the user must do",
   "steps": [{"id": "2.1", "name": "...", "est_min": 20, "state": "todo|run|done|skip|fail",
              "start": epoch_s, "end": epoch_s, "job": "label", "log": "/path/to/log"}]}
Watch it:  watch -n2 -t -c python3 scripts/board.py
"""
import json
import os
import sys
import time

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PATH = sys.argv[1] if len(sys.argv) > 1 else os.path.join(WS, 'data', 'status', 'board.json')
C = {'g': '\033[32m', 'y': '\033[33m', 'r': '\033[31m', 'd': '\033[2m', 'b': '\033[1m', '0': '\033[0m'}


def bar(frac, width):
    frac = max(0.0, min(1.0, frac))
    n = int(round(frac * width))
    return '█' * n + '░' * (width - n)


def last_line(path):
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            f.seek(max(0, f.tell() - 4096))
            lines = [ln for ln in f.read().decode('utf-8', 'replace').splitlines() if ln.strip()]
        return lines[-1].strip()[:110] if lines else ''
    except OSError:
        return ''


def main():
    try:
        with open(PATH) as f:
            b = json.load(f)
    except (OSError, ValueError) as e:
        print(f'no board yet ({PATH}: {e})')
        return
    now = time.time()
    steps = b.get('steps', [])
    total_est = sum(s['est_min'] for s in steps if s.get('state') != 'skip') or 1
    # speed factor from finished steps: actual / estimated
    done_est = sum(s['est_min'] for s in steps if s.get('state') == 'done')
    done_act = sum((s['end'] - s['start']) / 60 for s in steps
                   if s.get('state') == 'done' and s.get('start') and s.get('end'))
    speed = min(3.0, max(0.3, done_act / done_est)) if done_est > 0 and done_act > 0 else 1.0
    progress = 0.0
    remaining = 0.0
    for s in steps:
        st = s.get('state', 'todo')
        if st == 'done':
            progress += s['est_min']
        elif st == 'run':
            el = (now - s.get('start', now)) / 60
            progress += min(0.95, el / (s['est_min'] * speed)) * s['est_min']
            remaining += max(0.5, s['est_min'] * speed - el)
        elif st in ('todo', 'fail'):
            remaining += s['est_min'] * speed
    pct = progress / total_est
    eta = time.strftime('%H:%M', time.localtime(now + remaining * 60))
    print(f"{C['b']} STRIDE · {b.get('title', '')}{C['0']}   {time.strftime('%H:%M:%S')}")
    print(f" {C['g']}{bar(pct, 30)}{C['0']} {pct * 100:3.0f} %   ETA {eta} (+{remaining:.0f} min)\n")
    for s in steps:
        st = s.get('state', 'todo')
        el = 0.0
        if s.get('start'):
            el = ((s.get('end') or now) - s['start']) / 60
        mark = {'done': f"{C['g']}✓", 'run': f"{C['y']}▶", 'fail': f"{C['r']}✗",
                'skip': f"{C['d']}–"}.get(st, f"{C['d']}·")
        line = f" {mark} {s['id']:<4} {s['name']:<40} {el:4.0f}/{s['est_min']:<3} min"
        if st == 'run':
            line += f"  {bar(el / s['est_min'], 12)}"
            if s.get('job'):
                line += f"  job: {s['job']}"
        print(line + C['0'])
        if st == 'run' and s.get('log'):
            ll = last_line(s['log'])
            if ll:
                print(f"   {C['d']}└ {ll}{C['0']}")
    w = b.get('waiting', '')
    print()
    if w:
        print(f" {C['r']}{C['b']}⚠ WAITING ON YOU:{C['0']} {w}")
    else:
        print(f" {C['d']}nothing needed from you right now{C['0']}")
    if b.get('note'):
        print(f" {C['d']}{b['note']}{C['0']}")


if __name__ == '__main__':
    main()
