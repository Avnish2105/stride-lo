#!/usr/bin/env python3
"""Live progress page for the GrandTour LIO session (stdlib only, read-only).

  python3 benchmarks/grandtour/lio_dashboard.py [--port 8765]
Open http://localhost:8765 (VS Code forwards the port). Refreshes every 5 s. Shows every phase
with a progress bar and its time estimate, the overall finish time along the dependency graph,
the latest log lines, the current benchmark summaries and the newest plots in data/grandtour/lio.

ETA: compute phases = remaining items x median item time / workers (measured); before the first
item, and for code phases, = budget - elapsed (at least 15 % of the budget while still running).
A pending phase starts when its last dependency is estimated to finish.
"""
import argparse
import html
import json
import statistics
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIO = REPO / 'data/grandtour/lio'
SUMMARIES = [('STRIDE v2 / LIO (bench_v2)', REPO / 'data/grandtour/bench_v2/SUMMARY.md'),
             ('previous comparison (bench, 12-04 STRIDE)', REPO / 'data/grandtour/bench/SUMMARY.md')]
TEXTS = [('Diagnosis', LIO / 'DIAGNOSIS.md'), ('Report', LIO / 'REPORT.md')]


def remaining_s(p, now):
    if p['status'] in ('done', 'skipped', 'failed'):
        return 0.0
    budget = p['budget_min'] * 60
    if p['kind'] == 'compute' and p['item_s'] and p['total']:
        left = max(p['total'] - p['done'], 0)
        return statistics.median(p['item_s']) * left / max(p.get('workers') or 1, 1)
    if p['status'] == 'running' and p['started']:
        return max(budget - (now - p['started']), 0.15 * budget)
    return budget


def schedule(phases, now):
    """Estimated finish time per phase along the dependency graph."""
    by_id = {p['id']: p for p in phases}
    fin = {}

    def f(pid):
        if pid in fin:
            return fin[pid]
        p = by_id[pid]
        if p['status'] in ('done', 'skipped', 'failed'):
            fin[pid] = p['finished'] or now
        elif p['status'] == 'running':
            fin[pid] = now + remaining_s(p, now)
        else:
            start = max([now] + [f(d) for d in p['deps'] if d in by_id])
            fin[pid] = start + remaining_s(p, now)
        return fin[pid]
    for p in phases:
        f(p['id'])
    return fin


def dur(s):
    s = int(max(s, 0))
    return f'{s // 3600}h {s % 3600 // 60:02d}m' if s >= 3600 else f'{s // 60}m {s % 60:02d}s'


COLORS = {'done': '#2e7d32', 'running': '#1565c0', 'pending': '#9e9e9e', 'failed': '#c62828', 'skipped': '#757575'}


def page():
    now = time.time()
    try:
        st = json.loads((LIO / 'progress.json').read_text())
    except (OSError, ValueError):
        st = None
    out = ['<!doctype html><html><head><meta charset="utf-8"><meta http-equiv="refresh" content="5">',
           '<title>STRIDE LIO progress</title><style>',
           'body{font:14px system-ui,sans-serif;margin:20px;background:#fafafa;color:#212121}',
           'table{border-collapse:collapse}td,th{padding:4px 8px;border-bottom:1px solid #ddd;text-align:left}',
           '.bar{width:220px;height:12px;background:#e0e0e0;border-radius:6px;overflow:hidden}',
           '.fill{height:100%}pre{background:#fff;border:1px solid #ddd;padding:8px;overflow-x:auto;font-size:12px}',
           '.big{font-size:22px;font-weight:600}img{max-width:48%;margin:4px;border:1px solid #ddd}',
           '</style></head><body><h2>STRIDE: GrandTour diagnosis + GTSAM IMU+LiDAR backend</h2>']
    if st is None:
        out.append('<p>No progress yet (data/grandtour/lio/progress.json missing).</p>')
    else:
        ph = st['phases']
        fin = schedule(ph, now)
        end = max(fin.values())
        n_done = sum(p['status'] in ('done', 'skipped') for p in ph)
        out.append(f'<p class="big">Estimated finish {time.strftime("%H:%M", time.localtime(end))} '
                   f'(in {dur(end - now)}) &nbsp;·&nbsp; {n_done}/{len(ph)} phases done &nbsp;·&nbsp; '
                   f'running for {dur(now - st["started"])}</p>')
        out.append(f'<p>Updated {time.strftime("%H:%M:%S")} (container clock). Time estimates: compute '
                   'phases from measured item times, code phases from the planned budget.</p>')
        out.append('<table><tr><th>phase</th><th>status</th><th>progress</th><th>items</th>'
                   '<th>time left</th><th>est. end</th><th>note</th></tr>')
        for p in ph:
            frac = (p['done'] / p['total']) if p['total'] else (1.0 if p['status'] in ('done', 'skipped') else 0.0)
            if p['status'] == 'running' and not p['total'] and p['started']:
                frac = min((now - p['started']) / (p['budget_min'] * 60), 0.95)
            c = COLORS.get(p['status'], '#9e9e9e')
            items = f"{p['done']}/{p['total']}" if p['total'] else ''
            left = '' if p['status'] in ('done', 'skipped', 'failed') else dur(fin[p['id']] - now)
            endt = time.strftime('%H:%M', time.localtime(fin[p['id']]))
            out.append(f'<tr><td>{html.escape(p["name"])}</td><td style="color:{c}">{p["status"]}</td>'
                       f'<td><div class="bar"><div class="fill" style="width:{100 * frac:.0f}%;background:{c}">'
                       f'</div></div></td><td>{items}</td><td>{left}</td><td>{endt}</td>'
                       f'<td>{html.escape(p.get("note", ""))}</td></tr>')
        out.append('</table>')
    try:
        lines = (LIO / 'progress.log').read_text(errors='replace').splitlines()[-25:]
    except OSError:
        lines = []
    out.append('<h3>Log</h3><pre>' + html.escape('\n'.join(lines)) + '</pre>')
    for title, path in TEXTS + SUMMARIES:
        if path.exists():
            out.append(f'<h3>{html.escape(title)}</h3><pre>{html.escape(path.read_text(errors="replace")[:20000])}</pre>')
    pngs = sorted(LIO.glob('**/*.png'), key=lambda q: q.stat().st_mtime, reverse=True)[:4]
    if pngs:
        out.append('<h3>Latest plots</h3>')
        out += [f'<img src="/img/{html.escape(str(q.relative_to(LIO)))}" title="{html.escape(q.name)}">' for q in pngs]
    out.append('</body></html>')
    return '\n'.join(out).encode()


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/img/'):
            q = (LIO / self.path[5:]).resolve()
            if LIO.resolve() in q.parents and q.suffix == '.png' and q.is_file():
                body, ctype = q.read_bytes(), 'image/png'
            else:
                self.send_error(404)
                return
        else:
            body, ctype = page(), 'text/html; charset=utf-8'
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--host', default='127.0.0.1')
    a = ap.parse_args()
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()
