#!/usr/bin/env python3
"""Live status page for the persistent-map session (stdlib only, read-only).

  python3 benchmarks/grandtour/pm_dashboard.py [--port 8766]
Open http://localhost:8766 (VS Code forwards the port). Refreshes every 5 s.

Reads data/grandtour/lio/pm_plan.json, or --plan FILE (written by the session):
  {"title": ..., "now": "what is happening", "steps": [{"id", "name", "status", "note",
   "budget_min", "started"}], "runs": [{"name", "label", "workers", "ref", "status"}],
   "results": {"columns": [...], "rows": [[...]]}, "log": ["HH:MM text", ...],
   "queue": [{"id", "name", "status", "note"}]}
A run may list its own "missions" (default: missions31.txt), a "sets" string, and a "screen" name: then
the panel of data/grandtour/lio/acc/screens/<name>.json (acc_screen.py score) is shown under the runs:
variant / baseline / FAST-LIO2 per mission, better or worse than the baseline coloured, and its pass
criteria.
Run progress comes from the files of data/grandtour/lio/stride_<name>/: a mission is done when
<m>.d/<m>.summary.json exists, running when <m>.d/suite.log exists without it. Time left = the
remaining missions' wall time in the reference run `ref` (same missions), scaled by how much
slower or faster the finished missions were, divided by the workers.
"""
import argparse
import html
import json
import shutil
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LIO = REPO / 'data/grandtour/lio'
PLAN = LIO / 'pm_plan.json'
MISSIONS = LIO / 'missions31.txt'
SCREENS = LIO / 'acc/screens'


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
    per = [(m, 'done', done[m]) if m in done else (m, 'running', dict(running)[m]) if m in dict(running)
           else (m, 'queued', exp(m)) for m in missions]
    return {'done': len(done), 'total': len(missions), 'running': running, 'left_s': left / workers,
            'scale': scale, 'exists': d.exists(), 'per': per}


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
.chip.done{background:color-mix(in srgb,var(--ok) 18%,transparent)}.chip.running{background:color-mix(in srgb,var(--mag) 20%,transparent)}
.chip.queued{opacity:.65}.good{color:var(--ok);font-weight:600}.bad{color:var(--red);font-weight:600}
.panel{border:1px solid var(--rule);border-radius:10px;padding:12px 14px;margin:12px 0}
.panel h3{margin:0 0 4px;font-size:17px}.crit{display:flex;flex-wrap:wrap;gap:6px;margin:8px 0}
.crit span{border-radius:8px;padding:2px 8px;font-size:13px}.crit .pass{background:color-mix(in srgb,var(--ok) 18%,transparent)}
.crit .fail{background:color-mix(in srgb,var(--red) 18%,transparent)}.crit .unk{background:var(--seal)}
table.m td,table.m th{padding:4px 6px;font-size:13px}td.sub{color:var(--mut)}
'''
FILL = {'done': 'var(--ok)', 'running': 'var(--mag)', 'failed': 'var(--red)'}


# (key, label, decimals, lower is better?) for the screen panel
METRICS = [('ate', 'ATE [m]', 3, True), ('ate_dbg', 'ATE debug odom [m]', 3, True), ('e01', '0.1 s [mm]', 1, True), ('e1', '1 s [mm]', 1, True),
           ('e10', '10 s [mm]', 1, True), ('r120', '120 s [m]', 3, True), ('scale10', 'scale 10 s [%]', 2, None),
           ('yaw120_med', 'yaw 120 s [°]', 2, True), ('yaw30_p99', 'yaw 30 s p99 [°]', 2, True),
           ('nees', 'mean NEES', 2, None), ('ndir', 'NEES p95 max dir', 1, True), ('avail', 'availability', 3, False),
           ('fa', 'false acc.', 0, True), ('losts', 'LOSTs', 0, True), ('p99_ms', 'p99 [ms]', 0, True),
           ('slide', 'SBB-1 slide [m]', 2, True)]
DIRS = ['rx', 'ry', 'rz', 'tx', 'ty', 'tz']


def screen_panel(r):
    """Per-mission table of one screen: variant value, then baseline and FAST-LIO2 underneath."""
    f = SCREENS / f'{r["screen"]}.json'
    try:
        doc = json.loads(f.read_text())
    except (OSError, ValueError):
        return ''
    e = html.escape
    ms = doc.get('missions', {})
    for m in ms.values():
        for k in 'vb':
            d = m[k].get('nees_dir_p95')
            if d:
                i = max(range(6), key=lambda j: d[j])
                m[k]['ndir'], m[k]['ndir_axis'] = d[i], DIRS[i]
    keys = [k for k in METRICS if any(m[x].get(k[0]) is not None for m in ms.values() for x in 'vbf')]
    o = [f'<div class="panel"><h3>{e(r.get("label", r["name"]))}</h3><div class="note">variant <b>{e(doc["name"])}</b> against '
         f'baseline <b>{e(doc["base"])}</b> and FAST-LIO2. Each cell: variant (bold), then baseline / FAST-LIO2. '
         f'Green: better than the baseline by more than 3 %, red: worse. Scale and NEES are not coloured (closer to the '
         f'truth is better, not lower).</div><div class="crit">']
    for c in doc.get('criteria', []):
        cls = 'pass' if c['ok'] else 'fail' if c['ok'] is False else 'unk'
        o.append(f'<span class="{cls}">{"PASS" if c["ok"] else "FAIL" if c["ok"] is False else "?"} · {e(c["text"])}: {e(str(c["value"]))}</span>')
    o.append('</div><div class="scroll"><table class="m"><tr><th>mission</th>' + ''.join(f'<th>{e(k[1])}</th>' for k in keys) + '</tr>')
    fmt = lambda v, n: '–' if v is None else f'{v:.{n}f}'
    for name, m in ms.items():
        o.append(f'<tr><td><b>{e(name)}</b></td>')
        for key, _, n, lower in keys:
            v, b, fl = m['v'].get(key), m['b'].get(key), m['f'].get(key)
            cls = ''
            if lower is not None and v is not None and b not in (None, 0):
                q = v / b if lower else b / v if v else 1
                cls = ' class="good"' if q < 0.97 else ' class="bad"' if q > 1.03 else ''
            ax = f' {m["v"].get("ndir_axis", "")}' if key == 'ndir' else ''
            o.append(f'<td class="n"><span{cls}>{fmt(v, n)}{ax}</span><div class="sub">{fmt(b, n)} / {fmt(fl, n)}</div></td>')
        o.append('</tr>')
    o.append('</table></div></div>')
    return ''.join(o)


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
        s = run_state(r, r.get('missions') or missions, now)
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
    du = shutil.disk_usage(REPO)
    o.append(f'<div class="kpi"><span>disk free</span><b>{du.free / 1e9:.0f} GB</b><span>keep 15 GB or more</span></div>')
    o.append(f'<div class="kpi"><span>updated</span><b>{time.strftime("%H:%M:%S")}</b><span>refreshes every 5 s</span></div>')
    o.append('</div></div></header><main class="main"><div class="wrap">')
    # runs table
    o.append('<h2>GrandTour runs (one at a time)</h2><div class="scroll"><table><tr><th>run</th><th>status</th>'
             '<th>progress</th><th>missions</th><th>time left</th><th>est. end</th><th>missions (time taken / elapsed / expected)</th></tr>')
    for r, s, status, end in rows:
        frac = s['done'] / max(s['total'], 1)
        run_now = ''.join(f'<span class="chip {st}">{e(m)} {dur(t)}</span>' for m, st, t in s['per'])
        if r.get('sets'):
            run_now += f'<div class="note">--set {e(r["sets"])}</div>'
        o.append(f'<tr><td><b>{e(r.get("label", r["name"]))}</b><div class="note">{e(r["name"])}</div></td>'
                 f'<td class="st {status}">{status}</td><td><div class="bar"><div class="fill" style="width:{100 * frac:.0f}%;'
                 f'background:{FILL.get(status, "var(--grey)")}"></div></div></td><td class="n">{s["done"]}/{s["total"]}</td>'
                 f'<td class="n">{"" if end is None else dur(end - now)}</td>'
                 f'<td class="n">{"" if end is None else time.strftime("%H:%M", time.localtime(end))}</td>'
                 f'<td><div class="chips">{run_now}</div></td></tr>')
    o.append('</table></div><p class="note">Time left uses the same missions\' wall time in the reference run, scaled by '
             'the speed of the missions finished so far, divided by the workers. Queued runs start when the one before ends.</p>')
    # screen panels (acc_screen.py output), newest run first
    panels = [screen_panel(r) for r in reversed(plan.get('runs', [])) if r.get('screen')]
    panels = [x for x in panels if x]
    if panels:
        o.append('<h2>Screen results</h2>')
        o.extend(panels)
    # queue
    if plan.get('queue'):
        o.append('<h2>Experiment queue</h2><div class="scroll"><table><tr><th>#</th><th>experiment</th><th>status</th><th>result / note</th></tr>')
        for q in plan['queue']:
            stt = q.get('status', 'pending')
            o.append(f'<tr><td><b>{e(q.get("id", ""))}</b></td><td>{e(q["name"])}</td><td class="st {stt}">{stt}</td>'
                     f'<td>{e(q.get("note", ""))}</td></tr>')
        o.append('</table></div>')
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
    ap.add_argument('--plan', default=str(PLAN), help='plan JSON written by the session')
    a = ap.parse_args()
    PLAN = Path(a.plan)
    ThreadingHTTPServer((a.host, a.port), H).serve_forever()
