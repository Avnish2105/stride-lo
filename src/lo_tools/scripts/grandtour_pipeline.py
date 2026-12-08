#!/usr/bin/env python3
"""GrandTour mission pipeline: download -> convert (+ delete raw) -> run, stages overlapping.

    grandtour_pipeline.py [--root data/grandtour] [--missions SPX-2,ARC-2|all]
                          [--dl-workers 3] [--conv-workers 2] [--run-workers 2]
                          [--run-cmd 'CMD {bag} {name} {out}'] [--stages download,convert,run]

- Downloads survive network drops: each file is fetched with `curl -C -` (resume) from a fresh
  presigned URL, aborted when the transfer stalls (< 1 kB/s for 60 s) and retried forever with
  backoff; the result must match the server's MD5. Restartable: finished stages are skipped
  (state in ROOT/state/<name>.json).
- Convert: grandtour_convert.py -> ROOT/ros2/<name>, then the raw bags are deleted.
- Run: optional shell command per converted mission (replay + score + triage).
- Live status: ROOT/STATUS.md (table), ROOT/progress.log, ROOT/expected_sizes.json
  (grandtour_dashboard.py shows all three).
Requires `klein login` (kleinkram) and its package in --pylib.
"""
import argparse
import base64
import hashlib
import json
import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

PROJECT = '921edfe8-6efa-4328-b55b-91aed48f7b9f'
STREAMS = ['livox', 'livox_imu', 'tf_minimal', 'cpt7_ie_tc', 'anymal_state', 'ap20_prism_position']
# Short names from the GrandTour paper (arXiv 2602.18164, mission table), in table order within
# each recording day; kleinkram names are release_<start time>. Durations are cross-checked.
NAMES = {
    '2024-10-01': ['ETH-1', 'ETH-2', 'ETH-3'],
    '2024-11-02': ['SPX-1', 'SPX-2', 'SPX-3', 'ICE-1'],
    '2024-11-03': ['SNOW-1', 'SNOW-2', 'SNOW-3', 'EIG-1', 'EIG-2'],
    '2024-11-04': ['GRI-1', 'CYN-1', 'CYN-2', 'HIL-1', 'RIV-1'],
    '2024-11-11': ['PIL-1', 'PIL-2', 'ROOT-1', 'HAUS-1'],
    '2024-11-14': ['HOEB-1', 'HOEB-2', 'HEAP-1', 'KAEB-1', 'KAEB-2', 'KAEB-3'],
    '2024-11-15': ['TRIM-1', 'ALB-1', 'ALB-2', 'ALB-3', 'LMB-1', 'LMB-2', 'LEE-1'],
    '2024-11-18': ['ARC-1', 'ARC-2', 'ARC-3', 'ARC-4', 'ARC-5', 'ARC-6', 'ARC-7'],
    '2024-11-25': ['LEICA-1', 'LEICA-2'],
    '2024-12-03': ['SBB-1', 'SBB-2'],
    '2024-12-09': ['CON-1', 'CON-2', 'CON-3', 'CON-4'],
}
REPO = Path(__file__).resolve().parents[3]


class Pipeline:
    def __init__(self, a):
        self.a = a
        self.root = Path(a.root)
        (self.root / 'state').mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.status = {}          # name -> dict(stage, detail, ...)
        self.expected = {}
        sys.path.insert(0, a.pylib)
        import kleinkram
        from kleinkram.api.client import AuthenticatedClient
        self.kk = kleinkram
        self.Client = AuthenticatedClient

    # ---------- bookkeeping
    def log(self, msg):
        line = f'{time.strftime("%H:%M:%S")} {msg}'
        print(line, flush=True)
        with self.lock, open(self.root / 'progress.log', 'a') as f:
            f.write(line + '\n')

    def state(self, name):
        p = self.root / 'state' / f'{name}.json'
        return json.loads(p.read_text()) if p.exists() else {}

    def save_state(self, name, **kv):
        s = self.state(name)
        s.update(kv)
        (self.root / 'state' / f'{name}.json').write_text(json.dumps(s, indent=1))

    def set(self, name, **kv):
        with self.lock:
            self.status.setdefault(name, {}).update(kv)
        self.write_status()

    def write_status(self):
        with self.lock:
            rows = sorted(self.status.items(), key=lambda kv: kv[1].get('order', 0))
            lines = ['| mission | kleinkram | stage | detail |', '|---|---|---|---|']
            for n, s in rows:
                lines.append(f"| {n} | {s.get('release', '')} | {s.get('stage', '')} | {s.get('detail', '')} |")
            done = sum(1 for _, s in rows if s.get('stage') == 'done')
            lines.insert(0, f'missions: {len(rows)}   done: {done}   updated {time.strftime("%H:%M:%S")}\n')
            tmp = self.root / 'STATUS.md.tmp'
            tmp.write_text('\n'.join(lines) + '\n')
            tmp.replace(self.root / 'STATUS.md')
            (self.root / 'expected_sizes.json').write_text(json.dumps(self.expected))

    # ---------- missions
    def missions(self):
        ms = self.kk.list_missions(project_ids=[PROJECT])
        by_day = {}
        for m in sorted(ms, key=lambda m: m.name):
            stamp = m.name.replace('release_', '')
            by_day.setdefault(stamp[:10], []).append((stamp, m))
        out = []
        for day, lst in sorted(by_day.items()):
            names = NAMES.get(day, [])
            for i, (stamp, m) in enumerate(lst):
                short = names[i] if i < len(names) and len(names) == len(lst) else stamp
                out.append({'name': short, 'release': stamp, 'id': str(m.id)})
        (self.root / 'missions.json').write_text(json.dumps(out, indent=1))
        return out

    # ---------- download
    def download_file(self, client, f, dest):
        from kleinkram.api.file_transfer import _get_file_download
        path = dest / f.name
        backoff = 5
        while True:
            have = path.stat().st_size if path.exists() else 0
            if have < f.size:
                try:
                    url = _get_file_download(client, f.id)
                except Exception as e:      # network down, token refresh, ...
                    self.log(f'  url for {f.name} failed ({type(e).__name__}); retry in {backoff}s')
                    time.sleep(backoff)
                    backoff = min(backoff * 2, 120)
                    continue
                r = subprocess.run(['curl', '-sS', '-L', '-C', '-', '--speed-limit', '1024',
                                    '--speed-time', '60', '--connect-timeout', '30', '-o', str(path), url],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
                now = path.stat().st_size if path.exists() else 0
                if r.returncode != 0 or now < f.size:
                    if now > have:
                        backoff = 5          # it made progress: retry quickly
                    msg = r.stderr.strip().splitlines()[-1] if r.stderr.strip() else f'rc={r.returncode}'
                    self.log(f'  {f.name}: interrupted at {now / 1e6:.0f}/{f.size / 1e6:.0f} MB ({msg}); '
                             f'resuming in {backoff}s')
                    time.sleep(backoff)
                    backoff = min(backoff * 2, 120)
                    continue
            if path.stat().st_size > f.size:
                self.log(f'  {f.name}: larger than expected, restarting it')
                path.unlink()
                continue
            md5 = hashlib.md5()
            with open(path, 'rb') as fh:
                for chunk in iter(lambda: fh.read(1 << 22), b''):
                    md5.update(chunk)
            if f.hash is None or base64.b64encode(md5.digest()).decode() == f.hash:
                return
            self.log(f'  {f.name}: MD5 mismatch, downloading it again')
            path.unlink()

    def stage_download(self, m):
        name = m['name']
        if self.state(name).get('downloaded') or self.state(name).get('converted'):
            return True
        client = self.Client()
        files = self.kk.list_files(mission_ids=[m['id']], file_names=[f'*_{s}.bag' for s in STREAMS])
        files = [f for f in files if any(f.name.endswith(f'_{s}.bag') for s in STREAMS)]
        with self.lock:
            for f in files:
                self.expected[f.name] = f.size
        total = sum(f.size for f in files)
        dest = self.root / 'raw' / m['release']
        dest.mkdir(parents=True, exist_ok=True)
        self.set(name, stage='downloading', detail=f'{len(files)} files, {total / 1e6:.0f} MB')
        t0 = time.time()
        for f in sorted(files, key=lambda f: f.size):     # small ones first: inspectable early
            self.download_file(client, f, dest)
        mbps = total / 1e6 / max(time.time() - t0, 1)
        self.save_state(name, downloaded=True, files=[f.name for f in files], bytes=total)
        self.log(f'{name}: downloaded {total / 1e6:.0f} MB in {time.time() - t0:.0f}s ({mbps:.1f} MB/s)')
        return True

    # ---------- convert
    def stage_convert(self, m):
        name = m['name']
        out = self.root / 'ros2' / name
        if self.state(name).get('converted'):
            return True
        if out.exists():
            shutil.rmtree(out)
        out.parent.mkdir(parents=True, exist_ok=True)
        self.set(name, stage='converting', detail='')
        t0 = time.time()
        r = subprocess.run([sys.executable, str(REPO / 'src/lo_tools/scripts/grandtour_convert.py'),
                            str(self.root / 'raw' / m['release']), str(out), '--pylib', self.a.pylib],
                           capture_output=True, text=True)
        if r.returncode != 0:
            self.set(name, stage='ERROR convert', detail=(r.stderr.strip().splitlines() or ['?'])[-1][:120])
            self.log(f'ERROR {name}: convert failed: {r.stderr.strip()[-400:]}')
            return False
        summary = r.stdout.strip().splitlines()[-1]
        self.save_state(name, converted=True, convert=summary)
        shutil.rmtree(self.root / 'raw' / m['release'], ignore_errors=True)
        self.log(f'{name}: converted in {time.time() - t0:.0f}s: {summary.split(" ", 4)[-1]}')
        return True

    # ---------- run
    def stage_run(self, m):
        name = m['name']
        if not self.a.run_cmd or self.state(name).get('ran'):
            return True
        out = self.root / 'runs' / name
        out.mkdir(parents=True, exist_ok=True)
        self.set(name, stage='running', detail='')
        cmd = self.a.run_cmd.format(bag=self.root / 'ros2' / name, name=name, out=out)
        t0 = time.time()
        r = subprocess.run(cmd, shell=True, capture_output=True, text=True)
        (out / 'run.log').write_text(r.stdout + r.stderr)
        if r.returncode != 0:
            self.set(name, stage='ERROR run', detail=(r.stderr.strip().splitlines() or ['?'])[-1][:120])
            self.log(f'ERROR {name}: run failed (see {out}/run.log)')
            return False
        head = (r.stdout.strip().splitlines() or [''])[-1][:160]
        self.save_state(name, ran=True, run=head)
        self.log(f'{name}: run done in {time.time() - t0:.0f}s: {head}')
        return True

    # ---------- orchestration
    def go(self):
        ms = self.missions()
        want = self.a.missions.split(',')     # named missions first, in order; 'all' = the rest
        first = [m for w in want for m in ms if w in (m['name'], m['release'])]
        rest = [m for m in ms if m not in first] if 'all' in want else []
        ms = first + rest
        stages = self.a.stages.split(',')
        for i, m in enumerate(ms):
            s = self.state(m['name'])
            stage = 'done' if s.get('ran') or (s.get('converted') and 'run' not in stages) else \
                    'converted' if s.get('converted') else 'downloaded' if s.get('downloaded') else 'queued'
            self.status[m['name']] = {'order': i, 'release': m['release'], 'stage': stage,
                                      'detail': s.get('run', s.get('convert', ''))[-90:]}
        self.write_status()
        self.log(f'pipeline: {len(ms)} missions, stages {stages}, workers dl={self.a.dl_workers} '
                 f'conv={self.a.conv_workers} run={self.a.run_workers}')
        q_dl, q_conv, q_run = queue.Queue(), queue.Queue(), queue.Queue()
        for m in ms:
            q_dl.put(m)

        def worker(qin, fn, qout, label):
            while True:
                m = qin.get()
                if m is None:
                    return
                try:
                    ok = fn(m)
                except Exception as e:      # keep the pipeline alive; the mission is marked
                    ok = False
                    self.set(m['name'], stage=f'ERROR {label}', detail=f'{type(e).__name__}: {e}'[:120])
                    self.log(f'ERROR {m["name"]}: {label}: {type(e).__name__}: {e}')
                if ok:
                    nxt = {'download': 'downloaded', 'convert': 'converted', 'run': 'done'}[label]
                    self.set(m['name'], stage=nxt)
                    if qout is not None:
                        qout.put(m)
                qin.task_done()

        pools = []
        def pool(n, qin, fn, qout, label, enabled):
            fn_ = fn if enabled else (lambda m: True)
            ts = [threading.Thread(target=worker, args=(qin, fn_, qout, label), daemon=True) for _ in range(n)]
            for t in ts:
                t.start()
            pools.append((qin, ts))
        pool(self.a.dl_workers, q_dl, self.stage_download, q_conv, 'download', 'download' in stages)
        pool(self.a.conv_workers, q_conv, self.stage_convert, q_run, 'convert', 'convert' in stages)
        pool(self.a.run_workers, q_run, self.stage_run, None, 'run', 'run' in stages)
        for qin, ts in pools:      # drain stage by stage
            qin.join()
            for _ in ts:
                qin.put(None)
            for t in ts:
                t.join()
        self.write_status()
        self.log('pipeline: all stages finished')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--root', default=str(REPO / 'data/grandtour'))
    ap.add_argument('--pylib', default=str(REPO / 'data/grandtour/pylib'))
    ap.add_argument('--missions', default='all')
    ap.add_argument('--stages', default='download,convert,run')
    ap.add_argument('--dl-workers', type=int, default=3)
    ap.add_argument('--conv-workers', type=int, default=2)
    ap.add_argument('--run-workers', type=int, default=2)
    ap.add_argument('--run-cmd', default='')
    Pipeline(ap.parse_args()).go()


if __name__ == '__main__':
    main()
