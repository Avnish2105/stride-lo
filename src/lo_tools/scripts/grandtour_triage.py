#!/usr/bin/env python3
"""Per-mission triage of a STRIDE run on a GrandTour bag: where and why STRIDE was wrong or absent.

    grandtour_triage.py RUN_DIR INPUT_BAG [--name NAME] [--json OUT] [--md OUT]

RUN_DIR is a bag_suite output dir holding <name>/ (the kept lo_replay output bag), <name>.summary.json
and <name>.eval.json. INPUT_BAG is the converted mission (sqlite3) with /ground_truth/odom (when
the mission has it) and /bridge/odom. Reports:
  - INIT: time to the first factor and whether the robot was moving before it (GrandTour missions
    start on the move; cold INIT waits for a standstill by design)
  - rejects by reason, LOSTs
  - factor errors vs GT per terrain class (flat / slope-or-stairs / standing, from GT pitch, height
    change and speed): rotation and translation RMS, mean NEES, false accepts (NEES > 40)
  - false-accept clusters (time, terrain) and the tilt drift of the debug odometry vs GT
  - a GT sanity check against the robot's own estimator (tilt agreement)
Findings (lines starting with FINDING) are what the reviewer reads first.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from trajmath import Trajectory, inv, pose_to_T, se3_log, so3_log   # noqa: E402

FA_NEES = 40.0


def read(uri, topics, storage):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    out = {t: [] for t in topics}
    if not want:
        return out
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    cls = {t: get_message(types[t]) for t in want}
    while r.has_next():
        tp, data, _ = r.read_next()
        out[tp].append(deserialize_message(data, cls[tp]))
    return out


def ns(s):
    return s.sec * 1_000_000_000 + s.nanosec


def traj(msgs):
    return Trajectory([ns(m.header.stamp) for m in msgs], [pose_to_T(m.pose.pose) for m in msgs])


def tilt(R):
    """Angle [deg] between the body z axis and world up: heading independent (GT's world is ENU,
    the robot estimator's is its own odom frame, so world-axis pitch/roll are not comparable)."""
    return float(np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0))))


def up_in_body(R):
    return R.T @ np.array([0.0, 0.0, 1.0])


def plot(path, name, rep, lo, head):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 6), gridspec_kw={'width_ratios': [1, 1.6]})
    if '_plot' in rep:
        R, cls, gt = rep['_plot']
        Q = np.array([T[:3, 3] for T in gt.T[::20]])
        ax[0].plot(Q[:, 0], Q[:, 1], color='#222', lw=1.2, label='ground truth')
        if lo is not None and len(lo):
            k0 = next((k for k in range(len(lo)) if gt.at(lo.t[k]) is not None), None)
            if k0 is not None:
                A = gt.at(lo.t[k0]) @ inv(lo.T[k0])   # anchored at STRIDE's first pose, no fit
                P = np.array([(A @ T)[:3, 3] for T in lo.T])
                ax[0].plot(P[:, 0], P[:, 1], color='#1f77b4', lw=1.0, label='STRIDE debug odometry')
        ax[0].axis('equal')
        ax[0].legend(loc='best', fontsize=9)
        ax[0].set_title('top view [m]')
        colors = {'flat walking': '#1f77b4', 'slope/stairs': '#d62728', 'standing': '#7f7f7f'}
        for c, col in colors.items():
            m = cls == c
            ax[1].semilogy(R[m, 0], np.maximum(R[m, 7], 1e-2), '.', ms=2.5, color=col, label=c)
        ax[1].axhline(6, color='#2ca02c', lw=1, label='ideal mean 6')
        ax[1].axhline(FA_NEES, color='#d62728', lw=1, ls='--', label='false accept 40')
        ax[1].set_xlabel('time since mission start [s]')
        ax[1].set_ylabel('factor NEES')
        tw = ax[1].twinx()
        tw.plot(R[:, 0], R[:, 8], color='#ff7f0e', lw=0.8, alpha=0.7)
        tw.set_ylabel('GT tilt [deg]', color='#ff7f0e')
        ax[1].legend(loc='upper left', fontsize=8, markerscale=4)
    else:
        ax[0].text(0.5, 0.5, 'no 6-DoF ground truth', ha='center', transform=ax[0].transAxes)
        ax[1].axis('off')
    fig.suptitle(head.replace('## ', '').replace('\n', '  '), fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('input_bag')
    ap.add_argument('--name', default=None)
    ap.add_argument('--json', default=None)
    ap.add_argument('--md', default=None)
    ap.add_argument('--png', default=None, help='overview plot (trajectory, NEES and pitch over time)')
    a = ap.parse_args()
    run = Path(a.run_dir)
    name = a.name or Path(a.input_bag).name
    summ = json.loads((run / f'{name}.summary.json').read_text())
    ev_p = run / f'{name}.eval.json'
    ev = json.loads(ev_p.read_text()) if ev_p.exists() else {}
    lines, findings = [], []
    rep = {'mission': name, 'summary': summ, 'eval': ev}

    inp = read(a.input_bag, ['/ground_truth/odom', '/bridge/odom', '/ground_truth/prism'], 'sqlite3')
    out = read(run / name, ['/stride_lo/factor', '/stride_lo/odometry'], 'mcap')
    factors = out['/stride_lo/factor']
    has_gt = len(inp['/ground_truth/odom']) > 10
    br = traj(inp['/bridge/odom']) if inp['/bridge/odom'] else None
    t_start = br.t[0] if br else (ns(factors[0].stamp_i) if factors else 0)

    # ---- INIT
    t_first = min((ns(f.stamp_j) for f in factors), default=None)
    if t_first is not None and br is not None:
        init_s = (t_first - t_start) / 1e9
        a0, a1 = br.at(br.t[0]), br.at(t_first)
        moved = float(np.linalg.norm(a1[:3, 3] - a0[:3, 3])) if a0 is not None and a1 is not None else float('nan')
        rep['init_s'], rep['init_moved_m'] = init_s, moved
        lines.append(f'INIT: first factor after {init_s:.1f} s; the robot moved {moved:.1f} m before it')
        if init_s > 10 and moved > 2:
            findings.append(f'INIT waited {init_s:.0f} s: the mission starts on the move (cold INIT needs a '
                            f'standstill, by design); availability is lowered by {init_s:.0f} s')
    lines.append(f"rejects {summ.get('rejected')} {summ.get('reject_reasons', {})}  LOSTs {summ.get('losts')}  "
                 f"availability {summ.get('availability', float('nan')):.3f}  deskew fallbacks {summ.get('deskew_fallbacks')}")
    if summ.get('losts', 0) > 0:
        findings.append(f"{summ['losts']} LOST episode(s)")

    if has_gt and factors:
        gt = traj(inp['/ground_truth/odom'])
        rows = []
        for f in factors:
            ti, tj = ns(f.stamp_i), ns(f.stamp_j)
            Gi, Gj = gt.at(ti), gt.at(tj)
            if Gi is None or Gj is None:
                continue
            G = inv(Gi) @ Gj
            e = se3_log(inv(G) @ pose_to_T(f.t_ij))
            C = np.array(f.covariance).reshape(6, 6)
            try:
                n = float(e @ np.linalg.solve(C, e))
            except np.linalg.LinAlgError:
                n = float('inf')
            p = tilt(Gj[:3, :3])
            speed = float(np.linalg.norm(G[:3, 3])) / max((tj - ti) / 1e9, 1e-3)
            rows.append(((tj - t_start) / 1e9, *e, n, p, Gj[2, 3], speed, f.health, f.flags))
        R = np.array(rows)
        # terrain class per factor: slope/stairs if the GT tilt > 8 deg within +-2 s, standing if slow
        t, pitch, speed = R[:, 0], R[:, 8], R[:, 10]
        steep = np.array([np.abs(pitch[(t > x - 2) & (t < x + 2)]).max() > 8.0 for x in t])
        standing = (speed < 0.05) & ~steep
        cls = np.where(steep, 'slope/stairs', np.where(standing, 'standing', 'flat walking'))
        lines.append('')
        lines.append('| terrain | factors | rot rms deg [x y z] | trans rms mm [x y z] | mean NEES | false accepts |')
        lines.append('|---|---|---|---|---|---|')
        rep['terrain'] = {}
        for c in ('flat walking', 'slope/stairs', 'standing'):
            m = cls == c
            if not m.any():
                continue
            rr = np.degrees(np.sqrt((R[m, 1:4] ** 2).mean(0)))
            tr = np.sqrt((R[m, 4:7] ** 2).mean(0)) * 1000
            fa = int((R[m, 7] > FA_NEES).sum())
            nees = float(np.mean(R[m, 7]))
            rep['terrain'][c] = {'factors': int(m.sum()), 'rot_rms_deg': rr.tolist(), 'trans_rms_mm': tr.tolist(),
                                 'mean_nees': nees, 'false_accepts': fa}
            lines.append(f'| {c} | {int(m.sum())} | {np.round(rr, 3).tolist()} | {np.round(tr, 1).tolist()} | '
                         f'{nees:.1f} | {fa} |')
        fa_t = t[R[:, 7] > FA_NEES]
        if len(fa_t):
            # clusters: false accepts closer than 5 s
            cl, cur = [], [fa_t[0]]
            for x in fa_t[1:]:
                if x - cur[-1] < 5:
                    cur.append(x)
                else:
                    cl.append(cur)
                    cur = [x]
            cl.append(cur)
            rep['fa_clusters'] = []
            lines.append('')
            lines.append('false-accept clusters (s from mission start): ' + ', '.join(
                f'{c[0]:.0f}-{c[-1]:.0f} s ({len(c)}, {cls[np.searchsorted(t, c[0])]})' for c in cl))
            for c in cl:
                rep['fa_clusters'].append({'t0': c[0], 't1': c[-1], 'n': len(c), 'terrain': str(cls[np.searchsorted(t, c[0])])})
            n_st = int(((R[:, 7] > FA_NEES) & steep).sum())
            findings.append(f'{len(fa_t)} false accepts (NEES > 40), {n_st} of them on slopes/stairs')
        rep['_plot'] = (R, cls, gt)
        # tilt drift of the debug odometry (attitude has no gravity reference in LO)
        lo = traj(out['/stride_lo/odometry'])
        if len(lo) > 10:
            A = None
            worst = 0.0
            for k in range(0, len(lo), 10):
                G = gt.at(lo.t[k])
                if G is None:
                    continue
                if A is None:
                    A = G[:3, :3] @ lo.T[k][:3, :3].T
                D = G[:3, :3] @ (A @ lo.T[k][:3, :3]).T
                w = np.degrees(so3_log(D))
                worst = max(worst, float(np.hypot(w[0], w[1])))
            rep['tilt_drift_max_deg'] = worst
            lines.append(f'debug odometry tilt drift vs GT: max {worst:.2f} deg')
        # GT sanity vs the robot's estimator (tilt only: its yaw drifts)
        if br is not None:
            d = []
            for x in gt.t[::400]:
                B = br.at(x)
                if B is None:
                    continue
                d.append(np.degrees(np.arccos(np.clip(up_in_body(gt.at(x)[:3, :3]) @ up_in_body(B[:3, :3]), -1, 1))))
            if d:
                d = np.array(d)
                rep['gt_vs_robot_tilt_p95_deg'] = float(np.percentile(d, 95))
                lines.append(f'GT sanity: tilt vs robot estimator p95 {np.percentile(d, 95):.2f} deg')
                if np.percentile(d, 95) > 2.0:
                    findings.append('GT tilt disagrees with the robot estimator (p95 > 2 deg): check GT')
    elif not has_gt:
        lines.append('no 6-DoF GT in this mission' + (f" (prism positions: {len(inp['/ground_truth/prism'])})"
                                                      if inp['/ground_truth/prism'] else ''))
        findings.append('no CPT7 6-DoF GT: NEES/false accepts not scored (position-only prism GT)'
                        if inp['/ground_truth/prism'] else 'no GT at all')

    head = (f"## {name}\n\nRPE {ev.get('rpe_trans_pct', float('nan')):.3f} %, {ev.get('rpe_rot_deg_per_m', float('nan')):.4f} deg/m, "
            f"mean NEES {ev.get('mean_nees', float('nan')):.2f}, false accepts {ev.get('false_accepts', '-')}, "
            f"availability {summ.get('availability', float('nan')):.3f}, t_med/p99 {summ.get('timing_median_ms', 0):.1f}/"
            f"{summ.get('timing_p99_ms', 0):.1f} ms\n")
    text = head + '\n' + '\n'.join(f'FINDING {f}' for f in findings) + '\n\n' + '\n'.join(lines) + '\n'
    rep['findings'] = findings
    if a.png:
        plot(a.png, name, rep, traj(out['/stride_lo/odometry']) if out['/stride_lo/odometry'] else None, head)
    rep.pop('_plot', None)
    print(text)
    if a.md:
        Path(a.md).write_text(text)
    if a.json:
        Path(a.json).write_text(json.dumps(rep, indent=1, default=float))


if __name__ == '__main__':
    main()
