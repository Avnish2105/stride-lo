#!/usr/bin/env python3
"""witness_margin.py RUN [--missions M ...]: how well would a witness check separate good factors
from false accepts? For every factor of data/grandtour/lio/stride_RUN: NEES against GT and the
discrepancy to the robot estimator (/bridge/odom, legs + IMU) over the same interval. Prints the
share of good factors (NEES <= 40) and the number of false accepts (STRIDE-caused: the robot
estimator agrees with GT) above each translation / rotation floor."""
import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import long_map_report as L  # noqa: E402


def one(args):
    root, n = args
    from evaluate import read_bag, stamp_ns, Trajectory, pose_to_T, se3_log, inv
    bag = Path(root) / f'{n}.d' / n
    if not bag.exists():
        return []
    d, _ = read_bag(str(bag), ['/stride_lo/factor', '/ground_truth/odom'])
    b, _ = read_bag(str(L.G / 'ros2' / n), ['/bridge/odom'])
    tr = lambda ms: Trajectory([stamp_ns(m.header.stamp) for m in ms], [pose_to_T(m.pose.pose) for m in ms])
    gt, br = tr(d['/ground_truth/odom']), tr(b['/bridge/odom'])
    out = []
    for f in d['/stride_lo/factor']:
        ti, tj = stamp_ns(f.stamp_i), stamp_ns(f.stamp_j)
        Gi, Gj, Bi, Bj = gt.at(ti), gt.at(tj), br.at(ti), br.at(tj)
        if any(x is None for x in (Gi, Gj, Bi, Bj)):
            continue
        dG, dB, dS = inv(Gi) @ Gj, inv(Bi) @ Bj, pose_to_T(f.t_ij)
        xi = se3_log(inv(dG) @ dS)
        nees = float(xi @ np.linalg.solve(np.array(f.covariance).reshape(6, 6), xi))
        sb = se3_log(inv(dB) @ dS)
        gb = se3_log(inv(dG) @ dB)
        out.append((nees, np.degrees(np.linalg.norm(sb[:3])), 1e3 * np.linalg.norm(sb[3:]),
                    np.degrees(np.linalg.norm(gb[:3])), 1e3 * np.linalg.norm(gb[3:]), (tj - ti) * 1e-9))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run')
    ap.add_argument('--missions', nargs='*')
    ap.add_argument('--workers', type=int, default=2)
    a = ap.parse_args()
    ms = a.missions or L.clean_missions()
    with ProcessPoolExecutor(a.workers) as ex:
        rows = np.array([r for rs in ex.map(one, [(str(L.run_dir(a.run)), m) for m in ms]) for r in rs])
    nees, sbr, sbt, gbr, gbt, dt = rows.T
    good = nees <= 40
    fa = (~good) & (gbt < 20) & (gbr < 0.3)          # robot estimator agrees with GT
    print(f'{a.run}: {len(rows)} factors, {good.sum()} good, {fa.sum()} STRIDE-caused false accepts '
          f'(robot estimator within 20 mm / 0.3 deg of GT)')
    print(f'  robot-estimator noise (GT vs robot) per factor: trans p50/p99 {np.percentile(gbt, 50):.1f}/'
          f'{np.percentile(gbt, 99):.1f} mm, rot p99 {np.percentile(gbr, 99):.2f} deg')
    for ft, fr in ((30, 0.3), (40, 0.4), (50, 0.5), (60, 0.6), (80, 0.8)):
        hit = (sbt > ft) | (sbr > fr)
        print(f'  floor {ft:3d} mm / {fr:.1f} deg: flags {100 * hit[good].mean():5.2f} % of good factors '
              f'({hit[good].sum()}), catches {hit[fa].sum()}/{fa.sum()} false accepts')


if __name__ == '__main__':
    main()
