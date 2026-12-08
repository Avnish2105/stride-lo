#!/usr/bin/env python3
"""Live status page for the persistent-map session (stdlib only, read-only).

  python3 benchmarks/grandtour/pm_dashboard.py [--port 8766]
Open http://localhost:8766 (VS Code forwards the port). Refreshes every 5 s.

Reads data/grandtour/lio/pm_plan.json (written by the session):
  {"title": ..., "now": "what is happening", "steps": [{"id", "name", "status", "note",
   "budget_min", "started"}], "runs": [{"name", "label", "workers", "ref", "status"}],
   "results": {"columns": [...], "rows": [[...]]}, "log": ["HH:MM text", ...]}
Run progress comes from the files of data/grandtour/lio/stride_<name>/: a mission is done when
<m>.d/<m>.summary.json exists, running when <m>.d/suite.log exists without it. Time left = the
remaining missions' wall time in the reference run `ref` (same missions), scaled by how much
slower or faster the finished missions were, divided by the workers.
"""
import argparse
import html
import json
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIO = REPO / 'data/grandtour/lio'
PLAN = LIO / 'pm_plan.json'
MISSIONS = LIO / 'missions31.txt'


def dur(s):
    s = int(max(s, 0))
    if s >= 3600:
        return f'{s // 3600} h {s % 3600 // 60:02d} min'
    return f'{s // 60} min {s % 60:02d} s' if s >= 60 else f'{s} s'


def walls(run):
    out = {}
    for f in (LIO / f'stride_{run}').glob('*.d/*.summary.json'):
        try:
            out[f.name[:-len('.summary.json')]] = float(json.loads(f.read_text())['wall_s'])
        except (OSError, ValueError, KeyError):
            pass
    return out


def run_state(r, missions, now):
    d = LIO / f'stride_{r["name"]}'
    done = walls(r['name'])
    running = []
    for m in missions:
        md = d / f'{m}.d'
        if m not in done and (md / 'suite.log').exists():
            running.append((m, now - (md / 'suite.log').stat().st_mtime))   # written at start, then at the end
    ref = walls(r.get('ref', 'lmbase'))
    common = [m for m in done if m in ref]
    scale = (sum(done[m] for m in common) / sum(ref[m] for m in common)) if common else 1.0
    med = sorted(ref.values())[len(ref) // 2] if ref else 100.0
    exp = lambda m: ref.get(m, med) * scale
    left = sum(exp(m) for m in missions if m not in done and m not in dict(running))
    left += sum(max(exp(m) - el, 0.1 * exp(m)) for m, el in running)
    workers = max(int(r.get('workers', 1)), 1)
    return {'done': len(done), 'total': len(missions), 'running': running, 'left_s': left / workers,
            'scale': scale, 'exists': d.exists()}


CSS = '''
:root{color-scheme:light dark;--bg:light-dark(#fbfbf2,#0d1c24);--ink:light-dark(#13242e,#e6eef2);
--mut:light-dark(#53646e,#9db0ba);--sea:light-dark(#bfe3ee,#123341);--seal:light-dark(#e4f3f8,#102a36);
--rule:light-dark(#d6d8cc,#24404d);--mag:light-dark(#d6127e,#ff4fa8);--ok:light-dark(#1d7a3e,#58c482);
--red:light-dark(#c9302c,#ff6b5e);--grey:light-dark(#9aa5ab,#5d717b)}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.5 system-ui,sans-serif}
.top{background:var(--sea);padding:20px max(4vw,16px)}.wrap{max-width:1200px;margin:0 auto}
h1{font-size:28px;margin:0 0 6px;letter-spacing:-.02em}h2{font-size:19px;margin:22px 0 8px}
.now{font-size:17px;max-width:80ch}.kpis{display:flex;flex-wrap:wrap;gap:10px;margin-top:12px}
.kpi{background:var(--bg);border-radius:10px;padding:10px 14px;min-width:11em}
.kpi b{display:block;font-size:24px;font-variant-numeric:tabular-nums}.kpi span{color:var(--mut);font-size:13px}
.main{padding:8px max(4vw,16px) 30px}
table{border-collapse:collapse;width:100%}td,th{padding:7px 8px;border-bottom:1px solid var(--rule);text-align:left;vertical-align:top}
th{font-size:13px;color:var(--mut);font-weight:600}td.n{text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
.bar{height:12px;background:var(--seal);border-radius:6px;overflow:hidden;min-width:140px}.fill{height:100%}
.st{font-weight:700;white-space:nowrap}.done{color:var(--ok)}.running{color:var(--mag)}.pending,.queued{color:var(--grey)}
.failed{color:var(--red)}.skipped{color:var(--grey)}
pre{background:var(--seal);border-radius:8px;padding:10px 12px;overflow-x:auto;font-size:13px;margin:0}
.chips{display:flex;flex-wrap:wrap;gap:4px}.chip{background:var(--seal);border-radius:12px;padding:0 8px;font-size:13px}
.scroll{overflow-x:auto}.note{color:var(--mut);font-size:13px}
'''
FILL = {'done': 'var(--ok)', 'running': 'var(--mag)', 'failed': 'var(--red)'}


def page():
    now = time.time()
    try:
        plan = json.loads(PLAN.read_text())
    except (OSError, ValueError):
        plan = {'title': 'Persistent map session', 'now': 'pm_plan.json not found yet', 'steps': [], 'runs': []}
    try:
        missions = MISSIONS.read_text().split()
    except OSError:
        missions = []
    e = html.escape
    # runs: sequential within the plan order (one heavy job at a time)
    rows, t_cursor = [], now
    for r in plan.get('runs', []):
        s = run_state(r, missions, now)
        status = r.get('status') or ('done' if s['done'] >= s['total'] else 'running' if s['running'] else 'queued')
        if status == 'done':
            end = None
        else:
            t_cursor += s['left_s']
            end = t_cursor
        rows.append((r, s, status, end))
    # steps: running/pending code steps after the runs, by budget
    step_end = t_cursor
    for st in plan.get('steps', []):
        if st.get('status') in ('running', 'pending'):
            b = st.get('budget_min', 30) * 60
            if st.get('status') == 'running' and st.get('started'):
                b = max(b - (now - st['started']), 0.15 * b)
            step_end += b
    finish = max(step_end, t_cursor)
    cur_run = next(((r, s) for r, s, stt, _ in rows if stt == 'running'), None)
    cur_step = next((st for st in plan.get('steps', []) if st.get('status') == 'running'), None)
    o = ['<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">',
         '<meta http-equiv="refresh" content="5"><title>STRIDE session status</title><style>', CSS, '</style></head><body>',
         f'<header class="top"><div class="wrap"><h1>{e(plan.get("title", ""))}</h1>',
         f'<div class="now"><b>Now:</b> {e(plan.get("now", ""))}</div><div class="kpis">']
    if cur_step:
        o.append(f'<div class="kpi"><span>current step</span><b style="font-size:17px">{e(cur_step["name"])}</b></div>')
    if cur_run:
        r, s = cur_run
        o.append(f'<div class="kpi"><span>{e(r.get("label", r["name"]))}</span><b>{s["done"]}/{s["total"]}</b>'
                 f'<span>missions, {dur(s["left_s"])} left</span></div>')
    n_done = sum(st.get('status') == 'done' for st in plan.get('steps', []))
    o.append(f'<div class="kpi"><span>steps done</span><b>{n_done}/{len(plan.get("steps", []))}</b></div>')
    o.append(f'<div class="kpi"><span>estimated finish (all steps)</span><b>{time.strftime("%H:%M", time.localtime(finish))}</b>'
             f'<span>in {dur(finish - now)}</span></div>')
    o.append(f'<div class="kpi"><span>updated</span><b>{time.strftime("%H:%M:%S")}</b><span>refreshes every 5 s</span></div>')
    o.append('</div></div></header><main class="main"><div class="wrap">')
    # runs table
    o.append('<h2>GrandTour runs (31 missions each, one at a time)</h2><div class="scroll"><table><tr><th>run</th><th>status</th>'
             '<th>progress</th><th>missions</th><th>time left</th><th>est. end</th><th>running now</th></tr>')
    for r, s, status, end in rows:
        frac = s['done'] / max(s['total'], 1)
        run_now = ''.join(f'<span class="chip">{e(m)} {dur(el)}</span>' for m, el in s['running'])
        o.append(f'<tr><td><b>{e(r.get("label", r["name"]))}</b><div class="note">{e(r["name"])}</div></td>'
                 f'<td class="st {status}">{status}</td><td><div class="bar"><div class="fill" style="width:{100 * frac:.0f}%;'
                 f'background:{FILL.get(status, "var(--grey)")}"></div></div></td><td class="n">{s["done"]}/{s["total"]}</td>'
                 f'<td class="n">{"" if end is None else dur(end - now)}</td>'
                 f'<td class="n">{"" if end is None else time.strftime("%H:%M", time.localtime(end))}</td>'
                 f'<td><div class="chips">{run_now}</div></td></tr>')
    o.append('</table></div><p class="note">Time left uses the same missions\' wall time in the reference run, scaled by '
             'the speed of the missions finished so far, divided by the workers. Queued runs start when the one before ends.</p>')
    # steps
    o.append('<h2>Plan</h2><div class="scroll"><table><tr><th>step</th><th>status</th><th>note</th><th>estimate</th></tr>')
    for st in plan.get('steps', []):
        stt = st.get('status', 'pending')
        est = '' if stt in ('done', 'skipped') else f'~{st.get("budget_min", 30)} min'
        o.append(f'<tr><td><b>{e(st["name"])}</b></td><td class="st {stt}">{stt}</td><td>{e(st.get("note", ""))}</td>'
                 f'<td class="n">{est}</td></tr>')
    o.append('</table></div>')
    # results
    res = plan.get('results')
    if res:
        o.append('<h2>Results so far</h2><div class="scroll"><table><tr>' +
                 ''.join(f'<th>{e(c)}</th>' for c in res['columns']) + '</tr>')
        for row in res['rows']:
            o.append('<tr>' + ''.join(f'<td{" class=n" if i else ""}>{e(str(v))}</td>' for i, v in enumerate(row)) + '</tr>')
        o.append('</table></div>')
        if res.get('note'):
            o.append(f'<p class="note">{e(res["note"])}</p>')
    log = plan.get('log', [])[-20:]
    if log:
        o.append('<h2>Log</h2><pre>' + e('\n'.join(reversed(log))) + '</pre>')
    o.append('</div></main></body></html>')
    return '\n'.join(o).encode()


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        body = page()
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8766)
    ap.add_argument('--host', default='127.0.0.1')
    a = ap.parse_args()
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()
