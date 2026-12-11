#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Recalibrate STRIDE's factor covariance from bags with ground truth, without replaying again.

  1. Replay with the covariance terms recorded (output bags kept):
       ros2 run stride_tools bag_suite.py OUT BAG... --robot ROBOT --config MY.yaml \
           --gt /ground_truth/odom --keep --sigma-terms
  2. Score the current values and fit new ones:
       ros2 run stride_tools sigma_calibrate.py OUT --config-values MY.yaml
           [--ref /robot/odom --ref-bags BAG_PARENT_DIR]
           [--set cov.kappa=25 ...] [--fit] [--max-nees 22]

Every emitted covariance is a sum of terms, each a fixed matrix times a coefficient from the
config (types/sigma_terms.hpp), so the NEES of every factor can be recomputed for any coefficients
in milliseconds. --fit searches the everyday terms (cov.kappa, cov.floor_rot_deg, cov.floor_trans,
cov.rate_rot, cov.rate_trans) for the most information (smallest mean log det Σ) such that:
  * no factor has NEES > 40 (false accept) or above --max-nees (margin for unseen data),
  * per-direction NEES p95 <= 3.84 in all six directions.
The rare-condition terms (gap, seed fallback, degenerate leak, weak directions, graph/witness
coverage, old-map guard) are never fitted: their conditions are too rare to estimate, and they
protect exactly those cases. A factor's NEES is taken against GT, or with --ref the smaller of
its NEES against GT and against that second estimate (a GT glitch is a factor the independent
estimate agrees with). Keep some bags out of the fit and check them afterwards with --set.
DECISIONS I73 has the GrandTour calibration this follows.
"""
import argparse
import glob
import os
import struct
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from evaluate import read_bag, stamp_ns  # noqa: E402
from trajmath import Trajectory, inv, pose_to_T, quat_to_R, se3_log  # noqa: E402

FA = 40.0
CHI2_1_95 = 3.84
D2R = np.pi / 180.0
IU = np.triu_indices(6)
# term ids (types/sigma_terms.hpp) -> (config key, kind): sq = key^2, deg = (key in deg)^2, lin = key
TERMS = {0: ('cov.kappa', 'lin'), 1: ('cov.weak_sigma', 'sq'), 2: (None, 'one'), 3: ('cov.degenerate_leak', 'sq'),
         4: ('cov.floor_rot_deg', 'deg'), 5: ('cov.floor_trans', 'sq'), 6: ('cov.fallback_rot_sigma', 'sq'),
         7: ('lidar_only.rot_sigma', 'sq'), 8: ('cov.rate_rot', 'sq'), 9: ('cov.rate_trans', 'sq'),
         10: ('cov.graph_check_scale', 'sq'), 11: ('cov.graph_check_scale', 'sq'),
         12: ('cov.post_degenerate_scale', 'sq'), 13: ('map.guard_scale', 'sq'), 14: ('map.guard_scale', 'sq'),
         15: ('map.guard_fail_rot_deg', 'deg'), 16: ('map.guard_fail_trans', 'sq'),
         17: ('cov.gap_rot_deg_per_s', 'deg'), 18: ('cov.gap_trans_per_s', 'sq'), 19: (None, 'one')}
MULTS = [(1, 'cov.fallback_scale'), (2, 'lidar_only.sigma_scale'), (4, 'cov.seed_fallback_scale'),
         (8, 'witness.resolve_sigma_scale')]
# stride_core defaults of every key above (a config file or --set overrides them)
DEFAULTS = {'cov.kappa': 20.0, 'cov.weak_sigma': 0.025, 'cov.degenerate_leak': 0.0, 'cov.floor_rot_deg': 0.05,
            'cov.floor_trans': 0.005, 'cov.fallback_rot_sigma': 0.05, 'lidar_only.rot_sigma': 0.01,
            'cov.rate_rot': 0.0, 'cov.rate_trans': 0.0, 'cov.graph_check_scale': 1.0,
            'cov.post_degenerate_scale': 1.0, 'map.guard_scale': 3.0, 'map.guard_fail_rot_deg': 1.0,
            'map.guard_fail_trans': 0.1, 'cov.gap_rot_deg_per_s': 0.0, 'cov.gap_trans_per_s': 0.0,
            'cov.fallback_scale': 4.0, 'lidar_only.sigma_scale': 2.0, 'cov.seed_fallback_scale': 1.0,
            'witness.resolve_sigma_scale': 4.0}
FIT = {'cov.kappa': (0.5, 200.0), 'cov.floor_rot_deg': (0.0, 1.0), 'cov.floor_trans': (0.0, 0.05),
       'cov.rate_rot': (0.0, 1.0), 'cov.rate_trans': (0.0, 5.0)}


def coefficient(tid, p):
    key, kind = TERMS[tid]
    if kind == 'one':
        return 1.0
    v = p[key]
    return v if kind == 'lin' else (v * D2R) ** 2 if kind == 'deg' else v * v


def multiplier(mask, p):
    m = 1.0
    for bit, key in MULTS:
        if mask & bit:
            m *= p[key]
    return m


def full(u):
    M = np.zeros(u.shape[:-1] + (6, 6))
    M[..., IU[0], IU[1]] = u
    M[..., IU[1], IU[0]] = u
    return M


def read_sidecar(path):
    """lo_replay --sigma-terms: per factor stamps, T_ij, final Σ and its terms."""
    b = open(path, 'rb').read()
    if b[:8] != b'STRSIG1\n':
        sys.exit(f'{path}: not a sigma-terms file')
    hdr = struct.Struct('<qq7dIB')
    o, out = 8, []
    while o < len(b):
        ti, tj, *rest = hdr.unpack_from(b, o)
        o += hdr.size
        cov = np.frombuffer(b, '<f8', 21, o)
        o += 168
        n = b[o]
        o += 1
        terms = []
        for _ in range(n):
            terms.append((b[o], b[o + 1], np.frombuffer(b, '<f8', 21, o + 2)))
            o += 170
        out.append((ti, tj, rest[:7], cov, terms))
    return out


def load_values(path):
    """Coefficient values from a robot/preset YAML (ros__parameters layout), over the defaults."""
    p = dict(DEFAULTS)
    if path:
        import yaml
        doc = yaml.safe_load(open(path))

        def walk(d, prefix):
            for k, v in d.items():
                key = f'{prefix}.{k}' if prefix else k
                if isinstance(v, dict):
                    walk(v, '' if k == 'ros__parameters' or (not prefix and k.startswith('/')) else key)
                elif key in p:
                    p[key] = float(v)
        for v in doc.values():
            if isinstance(v, dict):
                walk(v, '')
    return p


class Factors:
    def __init__(self, out_dir, gt_topic, ref_topic, ref_bags):
        xs, xr, groups, covs, names = [], [], {}, [], []
        n0 = 0
        for sc in sorted(glob.glob(os.path.join(out_dir, '*.sigma.bin'))):
            name = os.path.basename(sc)[:-len('.sigma.bin')]
            bag = os.path.join(out_dir, name)
            data, _ = read_bag(bag, [gt_topic])
            tr = lambda ms: Trajectory([stamp_ns(m.header.stamp) for m in ms], [pose_to_T(m.pose.pose) for m in ms])
            gt = tr(data[gt_topic])
            ref = None
            if ref_topic:   # lo_replay copies only the GT topic: read the reference from the input bag
                rd, _ = read_bag(os.path.join(ref_bags, name), [ref_topic])
                ref = tr(rd[ref_topic]) if rd[ref_topic] else None
            k = 0
            for ti, tj, pose, cov, terms in read_sidecar(sc):
                Gi, Gj = gt.at(ti), gt.at(tj)
                if Gi is None or Gj is None:
                    continue
                T = np.eye(4)
                T[:3, :3] = quat_to_R(pose[3], pose[4], pose[5], pose[6])
                T[:3, 3] = pose[:3]
                xs.append(se3_log(inv(inv(Gi) @ Gj) @ T))
                Ri, Rj = (ref.at(ti), ref.at(tj)) if ref else (None, None)
                xr.append(se3_log(inv(inv(Ri) @ Rj) @ T) if Ri is not None and Rj is not None else np.full(6, np.nan))
                covs.append(cov)
                for tid, mask, M in terms:
                    groups.setdefault((tid, mask), ([], []))
                    groups[(tid, mask)][0].append(n0 + k)
                    groups[(tid, mask)][1].append(M)
                k += 1
            names.append((name, k))
            n0 += k
        if not n0:
            sys.exit(f'no factors with GT in {out_dir} (bag_suite --keep --sigma-terms?)')
        self.n, self.names = n0, names
        self.xi, self.xr, self.cov = np.array(xs), np.array(xr), full(np.array(covs))
        self.groups = {k: (np.array(i), full(np.array(M))) for k, (i, M) in groups.items()}

    def sigma(self, p):
        S = np.zeros((self.n, 6, 6))
        for (tid, mask), (idx, M) in self.groups.items():
            np.add.at(S, idx, coefficient(tid, p) * multiplier(mask, p) * M)
        return S

    def score(self, p):
        S = self.sigma(p)
        nees = np.einsum('ni,ni->n', self.xi, np.linalg.solve(S, self.xi[..., None])[..., 0])
        eff = nees.copy()
        hi = (nees > 10) & ~np.isnan(self.xr).any(1)
        if hi.any():
            x = self.xr[hi]
            eff[hi] = np.minimum(nees[hi], np.einsum('ni,ni->n', x, np.linalg.solve(S[hi], x[..., None])[..., 0]))
        ndir = self.xi ** 2 / np.diagonal(S, axis1=1, axis2=2)
        return {'mean_nees': float(nees.mean()), 'median_nees': float(np.median(nees)),
                'dir_mean': ndir.mean(0), 'dir_p95': np.percentile(ndir, 95, 0),
                'false_accepts': int((nees > FA).sum()), 'false_accepts_eff': int((eff > FA).sum()),
                'max_nees_eff': float(eff.max()), 'mean_logdet': float(np.linalg.slogdet(S)[1].mean())}


def show(title, s):
    print(f'{title}: mean NEES {s["mean_nees"]:.3f} (median {s["median_nees"]:.3f}), false accepts '
          f'{s["false_accepts"]} ({s["false_accepts_eff"]} after the reference check), max NEES '
          f'{s["max_nees_eff"]:.1f}, log det {s["mean_logdet"]:.3f}')
    print('   per direction [rx ry rz tx ty tz]  mean ' + ' '.join(f'{v:.2f}' for v in s['dir_mean']) +
          '   p95 ' + ' '.join(f'{v:.2f}' for v in s['dir_p95']))


def fit(f, p0, max_nees):
    def ok(s):
        return s['false_accepts_eff'] == 0 and s['max_nees_eff'] <= max_nees and max(s['dir_p95']) <= CHI2_1_95
    p, cur = dict(p0), f.score(p0)
    if not ok(cur):
        print('the starting values already violate the constraints; raise --max-nees or start wider')
        return p, cur
    for steps in ((0.5, 0.7, 0.85, 1.15, 1.4, 2.0), (0.92, 0.96, 1.04, 1.08)):
        for _ in range(12):
            moved = False
            for k, (lo, hi) in FIT.items():
                best = None
                cands = {min(hi, max(lo, p[k] * s)) for s in steps} | ({0.0} if lo == 0.0 else set())
                if p[k] == 0.0:
                    cands |= {hi * 0.02, hi * 0.05}
                for v in sorted(cands - {p[k]}):
                    s = f.score(dict(p, **{k: v}))
                    if ok(s) and s['mean_logdet'] < (best or cur)['mean_logdet'] - 1e-6:
                        best, bv = s, v
                if best:
                    p[k], cur, moved = bv, best, True
            if not moved:
                break
    return p, cur


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out', help='bag_suite output directory (with --keep --sigma-terms)')
    ap.add_argument('--gt', default='/ground_truth/odom')
    ap.add_argument('--ref', default=None, help='second estimate (e.g. the robot estimator) for the GT-glitch check')
    ap.add_argument('--ref-bags', default=None, help='directory holding the input bags (<name> as in OUT) with --ref')
    ap.add_argument('--config-values', default=None, help='robot/preset YAML the replay used (coefficients)')
    ap.add_argument('--set', action='append', default=[], help='key=value, e.g. cov.kappa=25')
    ap.add_argument('--fit', action='store_true')
    ap.add_argument('--max-nees', type=float, default=22.0)
    a = ap.parse_args()
    p = load_values(a.config_values)
    if a.ref and not a.ref_bags:
        sys.exit('--ref needs --ref-bags (the input bags)')
    f = Factors(a.out, a.gt, a.ref, a.ref_bags)
    S = f.sigma(p)
    err = (np.linalg.norm((S - f.cov).reshape(f.n, -1), axis=1) / np.linalg.norm(f.cov.reshape(f.n, -1), axis=1)).max()
    print(f'{f.n} factors in {len(f.names)} bags; terms rebuild the emitted Σ to {err:.1e} with the config values'
          + ('' if err < 1e-6 else '  <- the values do not match the replay: pass --config-values'))
    show('config', f.score(p))
    for kv in a.set:
        k, v = kv.split('=')
        if k not in p:
            sys.exit(f'unknown key {k} (known: {", ".join(sorted(p))})')
        p[k] = float(v)
    if a.set:
        show('with --set', f.score(p))
    if a.fit:
        q, s = fit(f, p, a.max_nees)
        show('fitted', s)
        print('values: ' + ' '.join(f'{k}={q[k]:.4g}' + ('' if q[k] != p[k] else ' (unchanged)') for k in FIT))


if __name__ == '__main__':
    main()
