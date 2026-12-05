#!/usr/bin/env python3
"""Live GrandTour pipeline dashboard (Tk window, meant for the shared `scripts/screen` display).

Shows, refreshed every 2 s:
  - data/grandtour/STATUS.md      mission table written by grandtour_pipeline.py
  - downloads                     every *.bag under raw*/ with size, MB/s and % of expected size
  - data/grandtour/progress.log   last lines

    DISPLAY=:99 python3 src/lo_tools/scripts/grandtour_dashboard.py [data/grandtour] [--tuning]
--tuning: tuning sweep instead (tuning/STATUS.md, tuning/progress.log, tuning/curve.png and the
factor breakdown tuning/T0/breakdown.png). Read-only: it never writes anything.
"""
import json
import sys
import time
import tkinter as tk
from pathlib import Path

ARGS = [x for x in sys.argv[1:] if not x.startswith('--')]
TUNING = '--tuning' in sys.argv
ROOT = Path(ARGS[0] if ARGS else 'data/grandtour')
LOG_LINES = 14 if TUNING else 8
SRC = ROOT / 'tuning' if TUNING else ROOT
# (image, window title, geometry) shown below the text window, reloaded when the file changes
IMAGES = ([(ROOT / 'tuning/curve.png', 'sweep: false accepts vs mean NEES', '660x540+20+500'),
           (ROOT / 'tuning/T0/breakdown.png', 'baseline factor breakdown (T0)', '1220x540+690+500')] if TUNING else
          [(ROOT / 'latest.png', 'latest mission: trajectory vs GT, factor NEES vs terrain', '1360x560+20+490')])


def tail(path, n):
    try:
        return path.read_text(errors='replace').splitlines()[-n:]
    except OSError:
        return []


class Dash:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title('GrandTour tuning sweep' if TUNING else 'GrandTour pipeline')
        self.root.geometry('1880x460+20+20')
        self.text = tk.Text(self.root, font=('DejaVu Sans Mono', 11), bg='#111', fg='#ddd',
                            wrap='none')
        self.text.pack(fill='both', expand=True)
        self.text.tag_configure('h', foreground='#7fc7ff', font=('DejaVu Sans Mono', 12, 'bold'))
        self.text.tag_configure('warn', foreground='#ffb454')
        self.prev = {}   # path -> (t, size)
        self.imgs = []   # [path, label, mtime, PhotoImage]
        for path, title, geo in IMAGES:
            w = tk.Toplevel(self.root); w.title(title); w.geometry(geo)
            lab = tk.Label(w, bg='white', text=f'({path.name} not written yet)')
            lab.pack(fill='both', expand=True)
            self.imgs.append([path, lab, 0, None])
        self.tick()

    def downloads(self):
        expected = {}
        ej = ROOT / 'expected_sizes.json'   # written by the pipeline: file name -> bytes
        if ej.exists():
            try:
                expected = json.loads(ej.read_text())
            except ValueError:
                pass
        rows, now = [], time.time()
        for p in sorted(ROOT.glob('raw*/*/*.bag')):
            size = p.stat().st_size
            t0, s0 = self.prev.get(p, (now, size))
            rate = (size - s0) / max(now - t0, 1e-3) / 1e6
            self.prev[p] = (now, size)
            exp = expected.get(p.name)
            pct = f'{100 * size / exp:5.1f}%' if exp else '   ? '
            if exp and size >= exp:
                pct = ' done '
            rows.append(f'  {p.parent.name}/{p.name:52s} {size / 1e6:9.1f} MB  {pct}  {rate:6.2f} MB/s')
        return rows

    def tick(self):
        t = self.text
        t.delete('1.0', 'end')
        name = 'GrandTour tuning sweep' if TUNING else 'GrandTour pipeline'
        t.insert('end', f'{name}   {time.strftime("%H:%M:%S")}   ({SRC})\n\n', 'h')
        status = tail(SRC / 'STATUS.md', 80)
        t.insert('end', '\n'.join(status) + '\n\n' if status else '(no STATUS.md yet)\n\n')
        if not TUNING:
            t.insert('end', 'Downloads\n', 'h')
            rows = self.downloads()
            t.insert('end', '\n'.join(rows) + '\n\n' if rows else '  (none in progress)\n\n')
        t.insert('end', 'progress.log\n', 'h')
        for line in tail(SRC / 'progress.log', LOG_LINES):
            t.insert('end', line + '\n', 'warn' if any(k in line for k in ('FINDING', 'ERROR', 'FAILED', 'POINT')) else '')
        for e in self.imgs:
            path, lab = e[0], e[1]
            if path.exists() and path.stat().st_mtime != e[2]:
                try:
                    e[3] = tk.PhotoImage(file=str(path))
                    lab.configure(image=e[3], text='')
                    e[2] = path.stat().st_mtime
                except tk.TclError:
                    pass
        self.root.after(2000, self.tick)


if __name__ == '__main__':
    Dash().root.mainloop()
