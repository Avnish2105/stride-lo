#!/usr/bin/env python3
"""Why is a method's GrandTour score worse than another's? Quantitative attribution per mission.

  diagnose.py ROOT [--methods stride,stride_debug_odom,fastlio2] [--ref fastlio2] [--missions ...]
              [--summary-dir DIR] [--out data/grandtour/lio/diag] [--md data/grandtour/lio/DIAGNOSIS.md]

ROOT is a benchmark.py root (ROOT/<mission>/{gt,bridge,<method>}.tum). Everything is computed on
the 10 Hz GT grid with the same scope rules as benchmark.py / trajmath (tier A: own segments only;
tier B: own motion inside segments, a bridge across gaps, starting at the GT pose), vectorised so
32 missions x 3 methods run in a few minutes. Per mission and method:

 1 gaps (H1)    tier-B ATE with the gaps bridged by bridge.tum (B) vs by GT motion ("oracle", O), and
                S = tier B with the method's own motion across pose gaps inside one segment (STRIDE
                factors spanning rejected scans; trajmath's 0.2 s max_gap bridges those); coverage
                loss split into INIT wait, tail, gaps by length, plus rejects/LOSTs from
                <method>.extra.json or --summary-dir.
   calibration  stamp offset (native stamps vs 200 Hz GT) and constant body-frame offset X (hand-eye
                from 1 s motions) are estimated and removed for the attitude and condition analyses;
                lag-1 correlation of 0.1 s errors (jitter) and relative error up to 60 s horizons.
 2 tilt (H2)    the oracle tier-B trajectory re-integrated with each pose's roll/pitch replaced by
                GT's (method yaw, method body-frame translation steps: p+ = p + R_corr t_step);
                also yaw-only and full-rotation replacement; vertical/horizontal ATE split, tilt
                error max/final, yaw drift per 100 m, unaligned error vs distance (drift curve).
 3 conditions   0.1 s and 1 s interval errors binned by terrain (grandtour_triage rule: slope/stairs
   (H4)         if GT tilt > 8 deg within +-2 s, standing if GT speed < 0.05 m/s), GT speed and GT
                angular rate; pooled over missions, on the intervals both the method and --ref
                cover ("common") and per-condition coverage.
 4 revisits     share of time within R (3/10/20 m) of a place left and last visited > 30 s earlier (GT,
   (H3)         1 Hz); Spearman of (method - ref) ATE vs revisit share; 10 s drift in revisit windows.
 5 win/loss     per mission vs --ref with a dominant-cause tag (gaps / tilt / yaw / translation).

Writes OUT/diagnosis.json, OUT/*.png and the Markdown report --md.
"""
import argparse
import copy
import glob
import json
import math
import os
import sys
import time

import numpy as np
from scipy.ndimage import maximum_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.stats import spearmanr

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'lo_tools', 'scripts'))
from trajmath import WRONG_ROT_DEG, WRONG_TRANS_FRAC, WRONG_TRANS_M, umeyama_se3  # noqa: E402

# GT degraded / estimator froze (data/grandtour/tools/bench_summary.py, three-cornered hat)
EXCLUDED = {'ALB-1', 'CYN-2', 'HOEB-1', 'HOEB-2', 'ICE-1', 'KAEB-2', 'LEE-1', 'LMB-2'}
STEP_NS = 100_000_000
MAX_GAP_NS = 200_000_000
SPEED_BINS = [0.0, 0.05, 0.25, 0.5, 0.8, np.inf]           # m/s
RATE_BINS = [0.0, 5.0, 15.0, 30.0, 60.0, np.inf]           # deg/s
TERRAIN = ['flat', 'slope/stairs', 'standing']
DIST_BIN_M = 25.0
HORIZONS = (1, 10, 100, 300, 600)                         # interval lengths in grid steps (0.1 s)
REVISIT_RADII = (3.0, 10.0, 20.0)                       # m; the first one drives the windowed stats
COLORS = {'stride': '#257de0', 'fastlio2': '#f47230', 'stride_debug_odom': '#00b894', 'stride_lio': '#f2a600',
          'stride_lio_smoothed': '#ee7fac', 'stride_lio_leg': '#008a17', 'kiss_icp_r20': '#7c5cd6',
          'kiss_icp': '#9c9c9c'}
NAN = float('nan')
DIVERGED_M = 10.0                                          # tier-B ATE, as bench_summary.py


# ------------------------------------------------------------------ loading / sampling
class Traj:
    """Vectorised trajectory: int64 ns stamps, positions, scipy Rotation, segment ids."""

    def __init__(self, t, p, R, seg):
        self.t, self.p, self.R, self.seg = t, p, R, seg

    @staticmethod
    def load(path, segmented=True):
        a = np.loadtxt(path, comments='#', ndmin=2)
        if a.shape[0] == 0 or a.shape[1] < 8:
            return None
        a = a[np.argsort(a[:, 0], kind='stable')]
        t = np.round(a[:, 0] * 1e9).astype(np.int64)
        if not segmented:
            seg = np.zeros(len(t), dtype=np.int64)
        elif a.shape[1] > 8:                                    # 9th column: segment id
            seg = np.concatenate([[0], np.cumsum(a[1:, 8] != a[:-1, 8])])
        else:                                                   # split at gaps > MAX_GAP
            seg = np.concatenate([[0], np.cumsum(np.diff(t) > MAX_GAP_NS)])
        return Traj(t, a[:, 1:4].copy(), Rotation.from_quat(a[:, 4:8]), seg)

    def sample(self, ts, max_gap_ns=MAX_GAP_NS, respect_segments=True):
        """Interpolate at ts -> (valid, p, R as (N,3,3), seg). Same rule as trajmath Trajectory.at
        inside one segment; an interval crossing a segment boundary is invalid."""
        n = len(self.t)
        i = np.searchsorted(self.t, ts, side='left')
        ic = np.clip(i, 0, n - 1)
        exact = (i < n) & (self.t[ic] == ts)
        lo = np.clip(i - 1, 0, n - 1)
        hi = ic
        lo = np.where(exact, ic, lo)
        dtn = (self.t[hi] - self.t[lo]).astype(np.float64)
        valid = exact | ((i > 0) & (i < n) & (dtn <= max_gap_ns))
        if respect_segments:
            valid &= self.seg[lo] == self.seg[hi]
        a = np.where(exact | (dtn <= 0), 0.0, (ts - self.t[lo]) / np.where(dtn > 0, dtn, 1.0))
        a = np.clip(a, 0.0, 1.0)
        p = (1 - a)[:, None] * self.p[lo] + a[:, None] * self.p[hi]
        Rlo = self.R[lo]
        d = (Rlo.inv() * self.R[hi]).as_rotvec()
        R = (Rlo * Rotation.from_rotvec(a[:, None] * d)).as_matrix()
        return valid, p, R, self.seg[lo]


def tilt_deg(R):
    """Angle between body z and world up (heading independent), as grandtour_triage.tilt."""
    return np.degrees(np.arccos(np.clip(R[:, 2, 2], -1.0, 1.0)))


def yaw_of(R):
    return np.arctan2(R[:, 1, 0], R[:, 0, 0])


def rot_angle_deg(R):
    return np.degrees(np.linalg.norm(Rotation.from_matrix(R).as_rotvec(), axis=1))


def rel(Ra, pa, Rb, pb):
    """Relative motion a^-1 b: (R, t)."""
    RaT = np.transpose(Ra, (0, 2, 1))
    return RaT @ Rb, np.einsum('nij,nj->ni', RaT, pb - pa)


def compose(R0, p0, dR, dt):
    """Chain relative motions from (R0, p0): returns (N+1,3,3), (N+1,3)."""
    n = len(dR)
    R = np.empty((n + 1, 3, 3))
    p = np.empty((n + 1, 3))
    R[0], p[0] = R0, p0
    Rk, pk = R0.copy(), p0.copy()
    for k in range(n):
        pk = pk + Rk @ dt[k]
        Rk = Rk @ dR[k]
        if k % 500 == 499:                                      # re-orthonormalise
            u, _, vt = np.linalg.svd(Rk)
            Rk = u @ vt
        R[k + 1], p[k + 1] = Rk, pk
    return R, p


def ate_arrays(P, Q, mask=None):
    """Rigid (Umeyama, no scale) ATE: rmse, horizontal rmse, vertical rmse, aligned error vectors."""
    if mask is not None:
        P, Q = P[mask], Q[mask]
    if len(P) < 3:
        return NAN, NAN, NAN
    A = umeyama_se3(P, Q)
    e = (A[:3, :3] @ P.T).T + A[:3, 3] - Q
    return (float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))), float(np.sqrt(np.mean(np.sum(e[:, :2] ** 2, axis=1)))),
            float(np.sqrt(np.mean(e[:, 2] ** 2))))


def med(v):
    v = [x for x in v if x is not None and isinstance(x, (int, float)) and math.isfinite(x)]
    return float(np.median(v)) if v else NAN


def pct(v, q):
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    return float(np.percentile(v, q)) if v.size else NAN


def fmt(v, f='{:.3f}'):
    return f.format(v) if isinstance(v, (int, float)) and math.isfinite(v) else '-'


# ------------------------------------------------------------------ per mission
class Mission:
    def __init__(self, d):
        self.name = os.path.basename(os.path.normpath(d))
        self.dir = d
        gt = Traj.load(os.path.join(d, 'gt.tum'), segmented=False)
        self.gt = gt
        self.ts = np.arange(int(gt.t[0]), int(gt.t[-1]), STEP_NS, dtype=np.int64)
        self.gv, self.gp, self.gR, _ = gt.sample(self.ts, respect_segments=False)
        self.t0, self.t1 = int(gt.t[0]), int(gt.t[-1])
        bp = os.path.join(d, 'bridge.tum')
        self.bridge = None
        if os.path.exists(bp):
            b = Traj.load(bp, segmented=False)
            self.bv, self.bp_, self.bR, _ = b.sample(self.ts, respect_segments=False)
            self.bridge = True
        # GT features per grid point
        steps = np.linalg.norm(np.diff(self.gp, axis=0), axis=1)
        steps[~(self.gv[1:] & self.gv[:-1])] = 0.0
        self.dist = np.concatenate([[0.0], np.cumsum(steps)])
        tilt = tilt_deg(self.gR)
        tilt[~self.gv] = 0.0
        self.steep = maximum_filter1d(tilt, size=41, mode='nearest') > 8.0   # +-2 s
        self.revisit = self._revisits()
        self.revisit_wide = {rad: self._revisits(radius=rad) for rad in REVISIT_RADII[1:]}

    @staticmethod
    def raw_of(M):
        return getattr(M, 'raw', M)

    def _revisits(self, radius=3.0, ttl_s=30):
        idx = np.arange(0, len(self.ts), 10)                   # 1 Hz
        idx = idx[self.gv[idx]]
        P = self.gp[idx]
        tree = cKDTree(P)
        flag = np.zeros(len(idx), dtype=bool)
        for k, nb in enumerate(tree.query_ball_point(P, radius)):
            s = set(nb)
            j = k
            while j - 1 in s:                                   # current continuous stay
                j -= 1
            earlier = [n for n in nb if n < j]
            if earlier and k - max(earlier) > ttl_s:
                flag[k] = True
        out = np.zeros(len(self.ts), dtype=bool)
        pos = np.clip(np.searchsorted(idx, np.arange(len(self.ts))), 0, len(idx) - 1)
        out[:] = flag[pos]
        return out

    def interval_features(self, k):
        """GT features of the grid intervals [j, j+k]: valid, speed, angular rate, terrain id."""
        n = len(self.ts) - k
        a, b = slice(0, n), slice(k, k + n)
        gvalid = self.gv[a] & self.gv[b]
        Rr, tr = rel(self.gR[a], self.gp[a], self.gR[b], self.gp[b])
        dt = k * STEP_NS / 1e9
        speed = np.linalg.norm(tr, axis=1) / dt
        rate = rot_angle_deg(Rr) / dt
        terr = np.where(self.steep[a], 1, np.where(speed < 0.05, 2, 0))
        return gvalid, Rr, tr, speed, rate, terr


def own_intervals(mv, mseg, mR, mp, k):
    n = len(mv) - k
    a, b = slice(0, n), slice(k, k + n)
    ok = mv[a] & mv[b] & (mseg[a] == mseg[b])
    Rr, tr = rel(mR[a], mp[a], mR[b], mp[b])
    return ok, Rr, tr


def interval_errors(M, feats, own, k):
    gvalid, GR, gt_t, speed, rate, terr = feats
    ok, MR, mt = own
    et = np.linalg.norm(mt - gt_t, axis=1)
    er = rot_angle_deg(np.transpose(GR, (0, 2, 1)) @ MR)
    gnorm = np.linalg.norm(gt_t, axis=1)
    wrong = (et > WRONG_TRANS_M + WRONG_TRANS_FRAC * gnorm) | (er > WRONG_ROT_DEG)
    return {'gvalid': gvalid, 'ok': ok & gvalid, 'et': et, 'er': er, 'wrong': wrong,
            'speed': speed, 'rate': rate, 'terr': terr, 'rev': M.revisit[:len(gvalid)]}


def corrected(M, R, p, mode):
    """Re-integrate (R, p) with the orientation replaced: 'tilt' (GT roll/pitch, own yaw),
    'yaw' (GT yaw, own roll/pitch), 'rot' (GT orientation). Body-frame steps are the method's."""
    dR, dt = rel(R[:-1], p[:-1], R[1:], p[1:])
    eu_m = Rotation.from_matrix(R).as_euler('ZYX')
    eu_g = Rotation.from_matrix(M.gR).as_euler('ZYX')
    if mode == 'tilt':
        eu = np.column_stack([eu_m[:, 0], eu_g[:, 1], eu_g[:, 2]])
    elif mode == 'yaw':
        eu = np.column_stack([eu_g[:, 0], eu_m[:, 1], eu_m[:, 2]])
    else:
        eu = eu_g
    C = Rotation.from_euler('ZYX', eu).as_matrix()
    C[~M.gv] = R[~M.gv]
    steps = np.einsum('nij,nj->ni', C[:-1], dt)
    return np.vstack([p[:1], p[0] + np.cumsum(steps, axis=0)])


def kabsch(A, B):
    """Rotation D minimising sum |B_k - D A_k|^2."""
    H = A.T @ B
    U, _, Vt = np.linalg.svd(H)
    S = np.eye(3)
    S[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    return Vt.T @ S @ U.T


def shifted(M, tau):
    """Shallow copy of M with GT sampled at grid + tau (features recomputed, terrain/revisit kept)."""
    if tau == 0.0:
        return M
    Mc = copy.copy(M)
    Mc.raw = M
    Mc.gv, Mc.gp, Mc.gR, _ = M.gt.sample(M.ts + int(round(tau * 1e9)), respect_segments=False)
    for k in HORIZONS:
        setattr(Mc, f'f{k}', Mc.interval_features(k))
    return Mc


def time_offset(M, tr, span=0.1):
    """Stamp offset tau [s]: the method's pose stamped t belongs to GT time t + tau. Fitted on the
    method's own consecutive poses (native stamps, no resampling of the method: resampling 10 Hz poses
    half-way between stamps averages neighbours and fakes an optimum near +-50 ms) against the 200 Hz GT
    at the shifted stamps; cost = mean of min(translation error, 5 cm). 10 ms grid over +-span, then 2 ms."""
    k = np.nonzero((tr.seg[1:] == tr.seg[:-1]) & (np.diff(tr.t) <= MAX_GAP_NS))[0]
    if len(k) < 100:
        return 0.0
    Ra, Rb = tr.R[k].as_matrix(), tr.R[k + 1].as_matrix()
    _, mt = rel(Ra, tr.p[k], Rb, tr.p[k + 1])

    def cost(tau):
        sh = int(round(tau * 1e9))
        va, pa, Ga, _ = M.gt.sample(tr.t[k] + sh, respect_segments=False)
        vb, pb, Gb, _ = M.gt.sample(tr.t[k + 1] + sh, respect_segments=False)
        ok = va & vb
        _, gt_t = rel(Ga, pa, Gb, pb)
        return float(np.mean(np.minimum(np.linalg.norm(mt - gt_t, axis=1)[ok], 0.05))) if ok.sum() > 100 else 1e9
    grid_ = np.arange(-span, span + 1e-9, 0.01)
    best = grid_[int(np.argmin([cost(x) for x in grid_]))]
    fine = best + np.arange(-0.008, 0.0081, 0.002)
    return float(round(fine[int(np.argmin([cost(x) for x in fine]))], 3))


def body_offset(M, mv, mseg, mR, mp):
    """Constant body-frame offset X = (D, l) between the method's and GT's base frame, from the 1 s
    relative motions: G_rel = X M_rel X^-1, i.e. rotvec_G = D rotvec_M and t_G = D t_M + (I - R_G) l.
    D from rotation axes + translation directions (Kabsch, two passes dropping the worst 10 %), l by
    least squares. A frame-convention / extrinsic difference, not odometry error: it leaves ATE alone
    but adds |D| x step length to every relative translation."""
    gvalid, GR, gt_t = M.f10[0], M.f10[1], M.f10[2]
    ok, MR, mt = own_intervals(mv, mseg, mR, mp, 10)
    sel = ok & gvalid & (np.linalg.norm(mt - gt_t, axis=1) < 0.3)
    if sel.sum() < 50:
        return np.eye(3), np.zeros(3)
    rg = Rotation.from_matrix(GR[sel]).as_rotvec()
    rm = Rotation.from_matrix(MR[sel]).as_rotvec()
    A = np.vstack([rm, mt[sel]])
    B = np.vstack([rg, gt_t[sel]])
    D = kabsch(A, B)
    res = np.linalg.norm(B - A @ D.T, axis=1)
    keep = res <= np.percentile(res, 90)
    D = kabsch(A[keep], B[keep])
    Mmat = np.eye(3)[None] - GR[sel]
    y = gt_t[sel] - mt[sel] @ D.T
    arm = np.linalg.lstsq(Mmat.reshape(-1, 3), y.reshape(-1), rcond=None)[0]
    if not np.all(np.isfinite(arm)) or np.linalg.norm(arm) > 2.0:
        arm = np.zeros(3)
    return D, arm


def analyse(M, method, extra):
    path = os.path.join(M.dir, f'{method}.tum')
    if not os.path.exists(path):
        return None
    tr = Traj.load(path)
    if tr is None or len(tr.t) < 10:
        return None
    mv, mp, mR, mseg = tr.sample(M.ts)
    r = {'mission': M.name, 'method': method, 'gt_path_m': float(M.dist[-1]),
         'duration_s': (M.t1 - M.t0) / 1e9}

    # ---- tier B, bridge vs oracle
    n = len(M.ts)
    stepok = mv[:-1] & mv[1:] & (mseg[:-1] == mseg[1:])
    oR, ot = rel(mR[:-1], mp[:-1], mR[1:], mp[1:])
    gR_, gt_ = rel(M.gR[:-1], M.gp[:-1], M.gR[1:], M.gp[1:])
    gok = M.gv[:-1] & M.gv[1:]
    if M.bridge:
        bR_, bt_ = rel(M.bR[:-1], M.bp_[:-1], M.bR[1:], M.bp_[1:])
        bok = M.bv[:-1] & M.bv[1:]
    else:
        bR_, bt_, bok = gR_, gt_, gok
    eye = np.broadcast_to(np.eye(3), (n - 1, 3, 3))
    zero = np.zeros((n - 1, 3))
    br_R = np.where(bok[:, None, None], bR_, eye)
    br_t = np.where(bok[:, None], bt_, zero)
    or_R = np.where(gok[:, None, None], gR_, br_R)                 # oracle: GT motion, bridge if no GT
    or_t = np.where(gok[:, None], gt_, br_t)
    R0, p0 = M.gR[0], M.gp[0]
    BR, Bp = compose(R0, p0, np.where(stepok[:, None, None], oR, br_R), np.where(stepok[:, None], ot, br_t))
    OR, Op = compose(R0, p0, np.where(stepok[:, None, None], oR, or_R), np.where(stepok[:, None], ot, or_t))
    gv = M.gv
    r['bridged_share'] = float(1 - stepok.mean())
    r['B_ate_m'], r['B_ate_h_m'], r['B_ate_v_m'] = ate_arrays(Bp, M.gp, gv)
    r['O_ate_m'], r['O_ate_h_m'], r['O_ate_v_m'] = ate_arrays(Op, M.gp, gv)
    own_pts = np.concatenate([[False], stepok]) | np.concatenate([stepok, [False]])
    r['O_own_ate_m'] = ate_arrays(Op, M.gp, gv & own_pts)[0]
    r['gap_ate_m'] = r['B_ate_m'] - r['O_ate_m']
    # tier B with the method's own motion across pose gaps inside one segment (a STRIDE factor spanning
    # rejected scans keeps the chain; trajmath's 0.2 s max_gap scores that span with the bridge instead)
    sv, sp_, sR, sseg = tr.sample(M.ts, max_gap_ns=10**13)
    stepS = sv[:-1] & sv[1:] & (sseg[:-1] == sseg[1:])
    sRr, stt = rel(sR[:-1], sp_[:-1], sR[1:], sp_[1:])
    _, SBp = compose(R0, p0, np.where(stepS[:, None, None], sRr, br_R), np.where(stepS[:, None], stt, br_t))
    r['S_ate_m'] = ate_arrays(SBp, M.gp, gv)[0]
    r['seg_coverage'] = float(stepS[gok].mean()) if gok.any() else NAN
    r['in_segment_gap_s'] = float(((stepS & ~stepok).sum()) * STEP_NS / 1e9)

    # ---- calibration: stamp offset (GT re-sampled at t + tau; the method is never resampled off its
    # grid) and constant body-frame offset X; the calibrated oracle is used for the attitude analysis
    tau = time_offset(M, tr)
    r['time_offset_s'] = tau
    r['time_offset_ms'] = tau * 1000
    Mc = shifted(M, tau)
    D, lev = body_offset(Mc, mv, mseg, mR, mp)
    r['offset_deg'] = float(np.degrees(np.linalg.norm(Rotation.from_matrix(D).as_rotvec())))
    r['offset_tilt_deg'] = float(np.degrees(np.arccos(np.clip(D[2, 2], -1, 1))))
    r['offset_rpy_deg'] = [float(x) for x in np.degrees(Rotation.from_matrix(D).as_euler('ZYX'))[::-1]]
    r['offset_lever_m'] = [float(x) for x in lev]
    mRc = mR @ D.T                                                  # M X^-1
    mpc = mp - np.einsum('nij,j->ni', mRc, lev)
    cR, ct = rel(mRc[:-1], mpc[:-1], mRc[1:], mpc[1:])
    cgR, cgt = rel(Mc.gR[:-1], Mc.gp[:-1], Mc.gR[1:], Mc.gp[1:])
    cgok = Mc.gv[:-1] & Mc.gv[1:]
    cor_R = np.where(cgok[:, None, None], cgR, br_R)
    cor_t = np.where(cgok[:, None], cgt, br_t)
    OR, Op = compose(Mc.gR[0], Mc.gp[0], np.where(stepok[:, None, None], cR, cor_R),
                     np.where(stepok[:, None], ct, cor_t))
    BR, Bp = compose(Mc.gR[0], Mc.gp[0], np.where(stepok[:, None, None], cR, br_R),
                     np.where(stepok[:, None], ct, br_t))
    M, gv = Mc, Mc.gv                   # from here on: calibrated GT
    r['Oc_ate_m'] = ate_arrays(Op, M.gp, gv)[0]

    # ---- coverage loss
    M0 = Mission.raw_of(M)
    cov = interval_errors(M0, M0.f1, own_intervals(mv, mseg, mR, mp, 1), 1)
    r['A01_coverage'] = float(cov['ok'][cov['gvalid']].mean())
    span = (M0.t1 - M0.t0) / 1e9
    r['init_wait_s'] = max(0.0, (int(tr.t[0]) - M.t0) / 1e9)
    r['tail_loss_s'] = max(0.0, (M.t1 - int(tr.t[-1])) / 1e9)
    inside = (tr.t >= M.t0) & (tr.t <= M.t1)
    tt, ss = tr.t[inside], tr.seg[inside]
    gaps = []
    if len(tt) > 1:
        brk = (np.diff(tt) > MAX_GAP_NS) | (ss[1:] != ss[:-1])
        gaps = (np.diff(tt)[brk] / 1e9).tolist()
    g = np.array(gaps)
    r['gap_count'] = int(len(g))
    r['gap_s_total'] = float(g.sum()) if len(g) else 0.0
    for lo_, hi_, tag in ((0, 1, 'lt1'), (1, 10, '1to10'), (10, 1e9, 'gt10')):
        r[f'gap_s_{tag}'] = float(g[(g >= lo_) & (g < hi_)].sum()) if len(g) else 0.0
    r['init_share'] = r['init_wait_s'] / span
    lost = 1 - cov['ok'][cov['gvalid']]
    terr = cov['terr'][cov['gvalid']]
    r['uncovered_by_terrain_s'] = {TERRAIN[c]: float(lost[terr == c].sum() * 0.1) for c in range(3)}
    if extra:
        for k in ('availability', 'losts', 'recoveries', 'chain_breaks', 'rejected', 'skipped', 'graph_gated',
                  'requests_missed', 'reject_reasons', 'scans', 'factors'):
            if k in extra:
                r[f'x_{k}'] = extra[k]

    # ---- tilt / yaw (on the oracle tier B: the method's own attitude, gaps exact)
    for mode in ('tilt', 'yaw', 'rot'):
        pc = corrected(M, OR, Op, mode)
        r[f'O_{mode}corr_ate_m'], r[f'O_{mode}corr_ate_h_m'], r[f'O_{mode}corr_ate_v_m'] = ate_arrays(pc, M.gp, gv)
    pcb = corrected(M, BR, Bp, 'tilt')
    r['B_tiltcorr_ate_m'] = ate_arrays(pcb, M.gp, gv)[0]
    upm = OR[:, 2, :]                      # body-frame up = R^T e_z = third row of R
    upg = M.gR[:, 2, :]
    terr_deg = np.degrees(np.arccos(np.clip(np.sum(upm * upg, axis=1), -1, 1)))
    terr_deg[~gv] = NAN
    yerr = np.degrees(np.unwrap(yaw_of(OR) - yaw_of(M.gR)))
    yerr[~gv] = NAN
    # tilt drift with the best constant world tilt removed (an initial attitude transient, e.g. a filter's
    # gravity estimate settling, otherwise counts for the whole mission): w = up of GT world in method world
    w = np.einsum('nij,nj->i', OR[gv], upg[gv])
    w /= max(np.linalg.norm(w), 1e-12)
    upa = np.einsum('nji,j->ni', OR, w)
    tad = np.degrees(np.arccos(np.clip(np.sum(upa * upg, axis=1), -1, 1)))
    tad[~gv] = NAN
    r['tilt_drift_med_deg'] = float(np.nanmedian(tad))
    r['tilt_drift_max_deg'] = float(np.nanmax(tad))
    r['tilt_world_offset_deg'] = float(np.degrees(np.arccos(np.clip(w[2], -1, 1))))
    r['tilt_err_max_deg'] = float(np.nanmax(terr_deg))
    r['tilt_err_final_deg'] = float(terr_deg[gv][-1])
    r['tilt_err_med_deg'] = float(np.nanmedian(terr_deg))
    r['yaw_err_final_deg'] = float(abs(yerr[gv][-1]))
    r['yaw_err_max_deg'] = float(np.nanmax(np.abs(yerr)))
    d = M.dist[gv]
    r['yaw_drift_deg_per_100m'] = float(abs(np.dot(d, yerr[gv]) / max(np.dot(d, d), 1e-9)) * 100.0)
    # drift curve: unaligned position error vs distance (oracle tier B starts at the GT pose)
    e_un = np.linalg.norm(Op - M.gp, axis=1)
    e_tc = np.linalg.norm(corrected(M, OR, Op, 'tilt') - M.gp, axis=1)
    nb = int(M.dist[-1] // DIST_BIN_M) + 1
    bins = (M.dist // DIST_BIN_M).astype(int)
    r['drift_curve_m'] = [float(np.nanmean(np.where(gv, e_un, NAN)[bins == b])) if np.any(gv & (bins == b)) else NAN
                          for b in range(nb)]
    r['drift_curve_tiltcorr_m'] = [float(np.nanmean(np.where(gv, e_tc, NAN)[bins == b]))
                                   if np.any(gv & (bins == b)) else NAN for b in range(nb)]
    r['tilt_curve_deg'] = [float(np.nanmean(terr_deg[bins == b])) if np.any(gv & (bins == b)) else NAN
                           for b in range(nb)]
    r['tilt_drift_curve_deg'] = [float(np.nanmean(tad[bins == b])) if np.any(gv & (bins == b)) else NAN
                                 for b in range(nb)]

    # ---- intervals (tier A): raw = benchmark numbers; calibrated (X applied) = conditions / revisits
    ivs = {}
    for k, tag in ((1, 'A01'), (10, 'A1'), (100, 'A10'), (300, 'A30'), (600, 'A60')):
        feats = getattr(M, f'f{k}')
        for cal in (False, True):
            ie = interval_errors(M, getattr(M0, f'f{k}') if not cal else feats,
                                 own_intervals(mv, mseg, mRc if cal else mR, mpc if cal else mp, k), k)
            ok = ie['ok']
            key = tag + ('c' if cal else '')
            r[f'{key}_trans_rms_mm'] = float(np.sqrt(np.mean(ie['et'][ok] ** 2)) * 1000) if ok.any() else NAN
            r[f'{key}_rot_rms_deg'] = float(np.sqrt(np.mean(ie['er'][ok] ** 2))) if ok.any() else NAN
            r[f'{key}_wrong_rate'] = float(ie['wrong'][ok].mean()) if ok.any() else NAN
            if cal and k <= 100:
                ivs[tag] = ie
            if not cal:
                ivs[f'raw_{tag}'] = (ok.copy(), ie['et'].copy())
                r[f'{tag}_coverage'] = float(ok[ie['gvalid']].mean()) if ie['gvalid'].any() else NAN
            if tag == 'A01' and not cal:    # lag-1 correlation of 0.1 s error vectors (-0.5 = white pose noise)
                e = own_intervals(mv, mseg, mR, mp, 1)[2] - M0.f1[2]
                okk = ok & (ie['et'] < 0.1)
                pr = okk[:-1] & okk[1:]
                a_, b_ = e[:-1][pr], e[1:][pr]
                r['jitter_rho01'] = float(np.sum(a_ * b_) / np.sqrt(np.sum(a_ ** 2) * np.sum(b_ ** 2))) \
                    if pr.sum() > 100 else NAN
        if tag == 'A1':                 # path-length ratio over covered 1 s intervals with > 0.2 m GT motion
            gl1 = np.linalg.norm(M.f10[2], axis=1)
            s1 = ok & (gl1 > 0.2)
            ml1 = np.linalg.norm(own_intervals(mv, mseg, mR, mp, 10)[2], axis=1)
            r['scale_1s'] = float(ml1[s1].sum() / gl1[s1].sum()) if s1.any() else NAN
    # drift in revisit windows (10 s intervals, % of GT distance, distance > 2 m)
    ie = ivs['A10']
    gl = np.linalg.norm(M.f100[2], axis=1)
    sel = ie['ok'] & (gl > 2.0)
    drift = ie['et'] / np.maximum(gl, 1e-9) * 100
    r['drift10_revisit_pct'] = float(np.median(drift[sel & ie['rev']])) if np.sum(sel & ie['rev']) >= 20 else NAN
    r['drift10_other_pct'] = float(np.median(drift[sel & ~ie['rev']])) if np.sum(sel & ~ie['rev']) >= 20 else NAN
    return r, ivs


# ------------------------------------------------------------------ aggregation
def bin_table(ivs_by_mission, methods, ref, tag):
    """Pooled per-condition stats. For each method: own-coverage set; and the 'common' set where
    the method and ref both have an interval."""
    rows = []
    groups = [('terrain', t, lambda ie, c=c: ie['terr'] == c) for c, t in enumerate(TERRAIN)]
    for lo, hi in zip(SPEED_BINS[:-1], SPEED_BINS[1:]):
        groups.append(('speed m/s', f'{lo:g}-{hi:g}', lambda ie, lo=lo, hi=hi: (ie['speed'] >= lo) & (ie['speed'] < hi)))
    for lo, hi in zip(RATE_BINS[:-1], RATE_BINS[1:]):
        groups.append(('ang rate deg/s', f'{lo:g}-{hi:g}', lambda ie, lo=lo, hi=hi: (ie['rate'] >= lo) & (ie['rate'] < hi)))
    groups.append(('revisit', 'yes', lambda ie: ie['rev']))
    groups.append(('revisit', 'no', lambda ie: ~ie['rev']))
    for gname, label, fn in groups:
        row = {'group': gname, 'bin': label}
        for m in methods:
            et, er, etc, erc, nok, ntot, wr = [], [], [], [], 0, 0, []
            for mi, d in ivs_by_mission.items():
                if m not in d:
                    continue
                ie = d[m][tag]
                cond = fn(ie) & ie['gvalid']
                ntot += int(cond.sum())
                s = cond & ie['ok']
                nok += int(s.sum())
                et.append(ie['et'][s])
                er.append(ie['er'][s])
                wr.append(ie['wrong'][s])
                if ref in d and m != ref:
                    c = s & d[ref][tag]['ok']
                    etc.append(ie['et'][c])
                    erc.append(ie['er'][c])
            et = np.concatenate(et) if et else np.array([])
            er = np.concatenate(er) if er else np.array([])
            wr = np.concatenate(wr) if wr else np.array([])
            row[m] = {'n': int(nok), 'coverage': nok / ntot if ntot else NAN,
                      'trans_med_mm': pct(et, 50) * 1000, 'trans_p95_mm': pct(et, 95) * 1000,
                      'trans_rms_mm': float(np.sqrt(np.mean(et ** 2))) * 1000 if et.size else NAN,
                      'rot_med_deg': pct(er, 50), 'rot_p95_deg': pct(er, 95),
                      'wrong': float(wr.mean()) if wr.size else NAN}
            if etc:
                etc, erc = np.concatenate(etc), np.concatenate(erc)
                row[m].update({'common_n': int(etc.size), 'common_trans_med_mm': pct(etc, 50) * 1000,
                               'common_trans_rms_mm': float(np.sqrt(np.mean(etc ** 2))) * 1000 if etc.size else NAN,
                               'common_trans_p95_mm': pct(etc, 95) * 1000, 'common_rot_med_deg': pct(erc, 50),
                               'common_rot_p95_deg': pct(erc, 95)})
        if ref in methods:      # ref on the common set with each other method
            for m in methods:
                if m == ref:
                    continue
                etc, erc = [], []
                for mi, d in ivs_by_mission.items():
                    if m in d and ref in d:
                        ie = d[ref][tag]
                        c = fn(ie) & ie['gvalid'] & ie['ok'] & d[m][tag]['ok']
                        etc.append(ie['et'][c])
                        erc.append(ie['er'][c])
                if etc:
                    etc, erc = np.concatenate(etc), np.concatenate(erc)
                    row[f'{ref}@{m}'] = {'common_trans_med_mm': pct(etc, 50) * 1000,
                                         'common_trans_rms_mm': float(np.sqrt(np.mean(etc ** 2))) * 1000
                                         if etc.size else NAN,
                                         'common_trans_p95_mm': pct(etc, 95) * 1000,
                                         'common_rot_med_deg': pct(erc, 50), 'common_rot_p95_deg': pct(erc, 95)}
        rows.append(row)
    return rows


def cause_tag(r, rr):
    """Dominant cause of r (method) being worse than rr (ref) on tier-B ATE."""
    if rr is None or not math.isfinite(r.get('B_ate_m', NAN)) or not math.isfinite(rr.get('B_ate_m', NAN)):
        return '-', {}
    c = {'gaps': r['gap_ate_m'],
         'tilt': r['Oc_ate_m'] - r['O_tiltcorr_ate_m'],
         'yaw': r['Oc_ate_m'] - r['O_yawcorr_ate_m'],
         'translation': r['O_rotcorr_ate_m'] - rr['O_ate_m']}
    c['gap scoring'] = r['B_ate_m'] - r.get('S_ate_m', r['B_ate_m'])
    if r['B_ate_m'] <= rr['B_ate_m']:
        return 'win', c
    if r.get('S_ate_m', NAN) <= rr['B_ate_m']:
        return 'gap scoring', c
    c = {k: v for k, v in c.items() if k != 'gap scoring'} | {'gap scoring': c['gap scoring']}
    best = max((k for k in c if k != 'gap scoring'), key=lambda k: c[k] if math.isfinite(c[k]) else -1e9)
    return (best if c[best] > 0 else 'mixed'), c


# ------------------------------------------------------------------ plots
def plots(out, res, methods, ref, cond01):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False,
                         'axes.grid': True, 'grid.color': '#e6e6e6', 'grid.linewidth': 0.6})
    files = []
    col = [COLORS.get(m, '#555555') for m in methods]
    # 1 attribution waterfall
    stages = [('B_ate_m', 'B: tier B\n(robot bridge)'), ('O_ate_m', 'O: GT-bridged\ngaps'),
              ('Oc_ate_m', 'Oc: O calibrated'), ('O_tiltcorr_ate_m', 'Oc + GT\nroll/pitch'),
              ('O_yawcorr_ate_m', 'Oc + GT yaw'), ('O_rotcorr_ate_m', 'Oc + GT\nrotation')]
    fig, ax = plt.subplots(figsize=(7.5, 3.4))
    w = 0.8 / len(methods)
    for i, m in enumerate(methods):
        v = [med([r[k] for r in res if r['method'] == m]) for k, _ in stages]
        x = np.arange(len(stages)) + (i - (len(methods) - 1) / 2) * w
        ax.bar(x, v, w * 0.92, color=col[i], label=m)
        for xi, vi in zip(x, v):
            if math.isfinite(vi):
                ax.text(xi, vi, f'{vi:.2f}', ha='center', va='bottom', fontsize=7, color='#333333')
    ax.set_xticks(np.arange(len(stages)), [s for _, s in stages])
    ax.set_ylabel('median ATE [m]')
    ax.set_ylim(0, ax.get_ylim()[1] * 1.2)
    ax.set_title('ATE attribution: gaps, then roll/pitch, yaw, full rotation replaced by GT (median of missions)')
    ax.legend(frameon=False, ncol=len(methods), loc='upper center')
    fig.tight_layout()
    f = os.path.join(out, 'attribution.png')
    fig.savefig(f, dpi=130)
    plt.close(fig)
    files.append(f)
    # 2 drift curves
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4))
    for i, m in enumerate(methods):
        rs = [r for r in res if r['method'] == m]
        for key, ax, ls in (('drift_curve_m', axs[0], '-'), ('drift_curve_tiltcorr_m', axs[0], '--'),
                            ('tilt_curve_deg', axs[1], '-'), ('tilt_drift_curve_deg', axs[1], '--')):
            L = max((len(r[key]) for r in rs), default=0)
            if not L:
                continue
            A = np.full((len(rs), L), NAN)
            for j, r in enumerate(rs):
                A[j, :len(r[key])] = r[key]
            cnt = np.sum(np.isfinite(A), axis=0)
            keep = cnt >= max(5, len(rs) // 3)
            x = (np.arange(L) + 0.5) * DIST_BIN_M
            with np.errstate(all='ignore'):
                y = np.nanmedian(A, axis=0)
            ax.plot(x[keep], y[keep], ls, color=col[i], lw=2 if ls == '-' else 1.4,
                    label=m + ((' (GT tilt)' if key.startswith('drift') else ' (world tilt removed)')
                               if ls == '--' else ''))
    axs[0].set_xlabel('GT distance [m]')
    axs[0].set_ylabel('unaligned position error [m]')
    axs[0].set_title('Drift (oracle gaps), median over missions')
    axs[0].legend(frameon=False, fontsize=7)
    axs[1].set_xlabel('GT distance [m]')
    axs[1].set_ylabel('tilt error [deg]')
    axs[1].set_title('Roll/pitch error vs distance')
    axs[1].legend(frameon=False, fontsize=7)
    fig.tight_layout()
    f = os.path.join(out, 'drift.png')
    fig.savefig(f, dpi=130)
    plt.close(fig)
    files.append(f)
    # 3 conditions (0.1 s, own coverage): median and p95
    groups = ['terrain', 'speed m/s', 'ang rate deg/s']
    fig, axs = plt.subplots(2, 3, figsize=(11, 5.6), sharey='row')
    for row, (key, lab) in enumerate((('trans_med_mm', 'median'), ('trans_p95_mm', 'p95'))):
        for ax, gname in zip(axs[row], groups):
            rows = [r for r in cond01 if r['group'] == gname]
            for i, m in enumerate(methods):
                v = [r[m][key] for r in rows]
                x = np.arange(len(rows)) + (i - (len(methods) - 1) / 2) * w
                ax.bar(x, v, w * 0.92, color=col[i], label=m)
            ax.set_xticks(np.arange(len(rows)), [r['bin'] for r in rows], fontsize=7)
            if row == 0:
                ax.set_title(gname)
        axs[row][0].set_ylabel(f'0.1 s translation error, {lab} [mm]')
    h, lab_ = axs[0][0].get_legend_handles_labels()
    fig.legend(h, lab_, loc='upper center', ncol=len(methods), frameon=False)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    f = os.path.join(out, 'conditions.png')
    fig.savefig(f, dpi=130)
    plt.close(fig)
    files.append(f)
    # 4 revisit scatter
    others = [m for m in methods if m != ref]
    if ref in methods and others:
        fig, ax = plt.subplots(figsize=(5.5, 3.6))
        for i, m in enumerate(others):
            xs, ys, ns = [], [], []
            for r in res:
                if r['method'] != m:
                    continue
                rr = next((q for q in res if q['method'] == ref and q['mission'] == r['mission']), None)
                if rr is None or r['diverged'] or rr['diverged']:
                    continue
                xs.append(r['revisit_share_r20'])
                ys.append(r['O_ate_m'] - rr['O_ate_m'])
                ns.append(r['mission'])
            ax.scatter(xs, ys, s=22, color=COLORS.get(m, '#555555'), label=m, edgecolor='white', linewidth=0.8)
            if m == others[0]:
                for x, y, nm in zip(xs, ys, ns):
                    ax.annotate(nm, (x, y), fontsize=6, xytext=(2, 2), textcoords='offset points', color='#555555')
        ax.axhline(0, color='#999999', lw=0.8)
        ax.set_xlabel('revisit share (within 20 m of a place left > 30 s ago)')
        ax.set_ylabel(f'oracle-gap ATE minus {ref} [m]')
        ax.set_yscale('symlog', linthresh=0.5)
        ax.legend(frameon=False, fontsize=7)
        fig.tight_layout()
        f = os.path.join(out, 'revisit.png')
        fig.savefig(f, dpi=130)
        plt.close(fig)
        files.append(f)
    return files


# ------------------------------------------------------------------ report
def report(md_path, out, root, res, methods, ref, cond01, cond1, corr, skipped, files, missions):
    def M(m, k, f='{:.3f}'):
        return fmt(med([r.get(k) for r in res if r['method'] == m]), f)
    L = [f'# GrandTour diagnosis: {", ".join(methods)} (ref {ref})', '',
         f'Root `{root}`, {len(missions)} missions (clean GT), medians over missions unless stated. '
         f'Tool: `benchmarks/grandtour/diagnose.py`; numbers: `{out}/diagnosis.json`.', '']

    m0 = methods[0]
    if ref in methods and m0 != ref:
        P = {(r['mission'], r['method']): r for r in res}
        ms_ = sorted({r['mission'] for r in res if (r['mission'], ref) in P and (r['mission'], m0) in P})
        wb = sum(P[(x, m0)]['B_ate_m'] <= P[(x, ref)]['B_ate_m'] for x in ms_)
        ws = sum(P[(x, m0)]['S_ate_m'] <= P[(x, ref)]['B_ate_m'] for x in ms_)
        c20 = corr.get(f'{m0}@r20', {})
        L += ['## Headline', '',
              f'- {m0} median tier-B ATE {M(m0, "B_ate_m")} m vs {ref} {M(ref, "B_ate_m")} m; scored with its own factors '
              f'across in-segment gaps (S) {M(m0, "S_ate_m")} m (segment coverage {M(m0, "seg_coverage")} vs A 0.1 s '
              f'coverage {M(m0, "A01_coverage")}). Missions won on B: {wb}/{len(ms_)}, on S: {ws}/{len(ms_)}.',
              f'- Attitude (oracle gaps, calibrated, median ATE): {M(m0, "Oc_ate_m")} m; GT roll/pitch '
              f'{M(m0, "O_tiltcorr_ate_m")}, GT yaw {M(m0, "O_yawcorr_ate_m")}, GT rotation {M(m0, "O_rotcorr_ate_m")} m '
              f'({ref}: {M(ref, "Oc_ate_m")} / {M(ref, "O_tiltcorr_ate_m")} / {M(ref, "O_yawcorr_ate_m")} / '
              f'{M(ref, "O_rotcorr_ate_m")}).',
              f'- Short term: A 0.1 s RMS {M(m0, "A01_trans_rms_mm", "{:.1f}")} vs {M(ref, "A01_trans_rms_mm", "{:.1f}")} mm, '
              f'jitter rho {M(m0, "jitter_rho01", "{:.2f}")} vs {M(ref, "jitter_rho01", "{:.2f}")}; 60 s on common '
              f'intervals {M(m0, "A60_common_rms_mm", "{:.0f}")} vs {M(m0, "A60_ref_common_rms_mm", "{:.0f}")} mm.',
              f'- Revisits (R 20 m): Spearman rho of (O ATE - {ref}) vs revisit share {fmt(c20.get("rho_O", NAN), "{:.2f}")} '
              f'(p {fmt(c20.get("p_O", NAN), "{:.2f}")}).', '']
    if skipped:
        L += ['Skipped: ' + '; '.join(skipped), '']
    div = [f'{r["method"]}/{r["mission"]} ({r["B_ate_m"]:.3g} m)' for r in res if r['diverged']]
    if div:
        L += [f'Diverged (tier-B ATE > {DIVERGED_M:g} m; in medians, excluded from pooled condition stats and '
              'correlations): ' + ', '.join(div) + '.', '']
    L += ['## 1 Attribution of tier-B ATE (median, m)', '',
          'B = gaps bridged by the robot estimator (benchmark tier B); O = gaps bridged by GT motion '
          '(oracle: what is left is the method\'s own error); Oc = O after removing the constant body-frame '
          'offset (section 2); then Oc with roll/pitch, yaw or the full orientation replaced by GT and the '
          'method\'s body-frame translation steps re-integrated (p+ = p + R_corr t_step).', '',
          'S = tier B, but the method\'s own motion across pose gaps inside one of its segments (a STRIDE factor '
          'spanning rejected scans keeps its chain; the benchmark\'s 0.2 s max_gap bridges that span with the '
          'robot estimator instead).', '',
          '| method | B ATE | S ATE | O ATE | O own pts | Oc | Oc + GT tilt | Oc + GT yaw | Oc + GT rot | B + GT tilt | '
          'B vert | B horiz | O vert | Oc+tilt vert |', '|' + '---|' * 14]
    for m in methods:
        L.append(f'| {m} | ' + ' | '.join(M(m, k) for k in (
            'B_ate_m', 'S_ate_m', 'O_ate_m', 'O_own_ate_m', 'Oc_ate_m', 'O_tiltcorr_ate_m', 'O_yawcorr_ate_m', 'O_rotcorr_ate_m',
            'B_tiltcorr_ate_m', 'B_ate_v_m', 'B_ate_h_m', 'O_ate_v_m', 'O_tiltcorr_ate_v_m')) + ' |')
    L += ['', '## 2 Coverage loss, attitude, frame offset (median)', '',
          '| method | A cov 0.1 s | segment cov | gap s inside segments | bridged | INIT wait s | tail s | gaps | '
          'gap s <1 s | 1-10 s | >10 s |', '|' + '---|' * 12]
    for m in methods:
        L.append(f'| {m} | {M(m, "A01_coverage")} | {M(m, "seg_coverage")} | {M(m, "in_segment_gap_s", "{:.1f}")} | '
                 f'{M(m, "bridged_share")} | {M(m, "init_wait_s", "{:.1f}")} | '
                 f'{M(m, "tail_loss_s", "{:.1f}")} | {M(m, "gap_count", "{:.0f}")} | {M(m, "gap_s_lt1", "{:.1f}")} | '
                 f'{M(m, "gap_s_1to10", "{:.1f}")} | {M(m, "gap_s_gt10", "{:.1f}")} |')
    L += ['', 'Attitude on Oc (oracle gaps, offset removed). Calibration (c): the stamp offset (method pose at t belongs to GT '
          'time t + offset, fitted on 0.1 s errors) and a constant body-frame offset X (rotation + lever arm '
          'between the method\'s and GT\'s base frame, fitted from 1 s motions) removed. "A ... c" = tier A '
          'RMS calibrated; section 3 and the attitude columns use the calibrated trajectory. jitter rho = lag-1 '
          'correlation of consecutive 0.1 s error vectors (-0.5: white pose noise that does not accumulate; '
          '0: random-walk drift; > 0: smooth bias). tilt err = from the GT start attitude; tilt drift = with the best '
          'constant world tilt removed (an initial transient such as a filter\'s gravity estimate settling).', '',
          '| method | tilt err med ° | max ° | final ° | tilt drift med ° | drift max ° | yaw final ° | yaw °/100 m | scale 1 s | stamp offset ms | '
          'offset ° | offset tilt ° | A 0.1 s mm | A 0.1 s c | A 1 s mm | A 1 s c | A 10 s mm | A 10 s c | jitter rho |',
          '|' + '---|' * 20]
    for m in methods:
        L.append(f'| {m} | ' + ' | '.join(M(m, k, f) for k, f in (
            ('tilt_err_med_deg', '{:.2f}'), ('tilt_err_max_deg', '{:.2f}'), ('tilt_err_final_deg', '{:.2f}'),
            ('tilt_drift_med_deg', '{:.2f}'), ('tilt_drift_max_deg', '{:.2f}'),
            ('yaw_err_final_deg', '{:.2f}'), ('yaw_drift_deg_per_100m', '{:.2f}'), ('scale_1s', '{:.4f}'),
            ('time_offset_ms', '{:.0f}'), ('offset_deg', '{:.2f}'), ('offset_tilt_deg', '{:.2f}'),
            ('A01_trans_rms_mm', '{:.1f}'),
            ('A01c_trans_rms_mm', '{:.1f}'), ('A1_trans_rms_mm', '{:.1f}'), ('A1c_trans_rms_mm', '{:.1f}'),
            ('A10_trans_rms_mm', '{:.0f}'), ('A10c_trans_rms_mm', '{:.0f}'), ('jitter_rho01', '{:.2f}'))) + ' |')
    L += ['', 'Relative translation error RMS [mm] vs horizon (tier A, raw). Own = all the method\'s own '
          'intervals (long ones only exist inside unbroken segments: selection bias for a gappy method); '
          f'common = intervals the method and {ref} both cover (method / {ref}). cov = share of intervals covered.', '',
          '| method | 0.1 s | 1 s | 10 s | 30 s | 60 s | cov 10 s | cov 60 s | common 1 s | common 10 s | common 30 s | '
          'common 60 s |', '|' + '---|' * 12]
    for m in methods:
        L.append(f'| {m} | ' + ' | '.join(M(m, f'{t}_trans_rms_mm', '{:.0f}' if t not in ('A01', 'A1') else '{:.1f}')
                                          for t in ('A01', 'A1', 'A10', 'A30', 'A60')) +
                 f' | {M(m, "A10_coverage", "{:.2f}")} | {M(m, "A60_coverage", "{:.2f}")} | ' +
                 ' | '.join(f'{M(m, f"{t}_common_rms_mm", "{:.0f}")} / {M(m, f"{t}_ref_common_rms_mm", "{:.0f}")}'
                            for t in ('A1', 'A10', 'A30', 'A60')) + ' |')
    xs = [r for r in res if r['method'] == methods[0] and 'x_reject_reasons' in r]
    if xs:
        reasons = {}
        for r in xs:
            for k, v in (r['x_reject_reasons'] or {}).items():
                reasons[k] = reasons.get(k, 0) + v
        tot = {k: sum(r.get(f'x_{k}', 0) or 0 for r in xs) for k in ('scans', 'rejected', 'skipped', 'losts',
                                                                    'graph_gated', 'requests_missed')}
        L += ['', f'{methods[0]} run summaries ({len(xs)} missions, sums): ' +
              ', '.join(f'{k} {v}' for k, v in tot.items()) + '; rejects by reason: ' +
              ', '.join(f'{k} {v}' for k, v in sorted(reasons.items(), key=lambda x: -x[1])) + '.']
    unc = {t: med([r['uncovered_by_terrain_s'][t] for r in res if r['method'] == methods[0]]) for t in TERRAIN}
    L += ['', f'{methods[0]} uncovered time by terrain (median s per mission): ' +
          ', '.join(f'{t} {fmt(v, "{:.1f}")}' for t, v in unc.items()) + '.']

    def cond_table(rows, title, m):
        T = ['', f'### {title}: {m} vs {ref}', '', f'Pooled over missions (diverged runs excluded). cov = {m}\'s '
             f'coverage of the condition; own = {m} on all its intervals; common = intervals both {m} and {ref} '
             'cover. Translation median / p95 / RMS [mm]; rotation median [°].', '',
             f'| condition | n | {m} cov | {ref} cov | {m} own | {m} common | {ref} common | rot {m} | rot {ref} |',
             '|' + '---|' * 9]

        def c3(d, pre=''):
            return ' / '.join(fmt(d.get(f'{pre}trans_{k}_mm', NAN), f) for k, f in
                              (('med', '{:.1f}'), ('p95', '{:.0f}'), ('rms', '{:.0f}')))
        for r in rows:
            s, q, sr = r[m], r.get(f'{ref}@{m}', {}), r.get(ref, {})
            T.append(f'| {r["group"]} {r["bin"]} | {s.get("common_n", s["n"])} | {fmt(s["coverage"])} | '
                     f'{fmt(sr.get("coverage", NAN))} | {c3(s)} | {c3(s, "common_")} | {c3(q, "common_")} | '
                     f'{fmt(s.get("common_rot_med_deg", NAN))} | {fmt(q.get("common_rot_med_deg", NAN))} |')
        return T
    L += ['', '## 3 Short-term error by condition']
    if ref in methods and methods[0] != ref:
        L += cond_table(cond01, '0.1 s intervals', methods[0])
        L += cond_table(cond1, '1 s intervals', methods[0])
        if len(methods) > 2:
            L += ['', 'Other methods: `conditions_0.1s` / `conditions_1s` in diagnosis.json.']
    L += ['', '## 4 Revisits (map forgetting)', '',
          'Revisit share = time within R of a place the robot left and last saw > 30 s earlier (GT, 1 Hz). '
          f'Spearman over missions (diverged excluded) of the method\'s ATE minus {ref}\'s (O: oracle gaps, B: '
          'tier B) and of log(O / ref O).', '',
          '| method | R m | share median | rho O diff | p | rho B diff | p | rho log ratio | p |', '|' + '---|' * 9]
    for k, c in corr.items():
        m = k.split('@')[0]
        L.append(f'| {m} | {c["radius_m"]:g} | {fmt(c["share_median"], "{:.2f}")} | {fmt(c["rho_O"], "{:.2f}")} | '
                 f'{fmt(c["p_O"], "{:.3f}")} | {fmt(c["rho_B"], "{:.2f}")} | {fmt(c["p_B"], "{:.3f}")} | '
                 f'{fmt(c["rho_ratio"], "{:.2f}")} | {fmt(c["p_ratio"], "{:.3f}")} |')
    L += ['', f'10 s drift [% of distance], median over missions, in revisit windows (R {REVISIT_RADII[0]:g} m) vs '
          'elsewhere: ' + '; '.join(f'{m} {M(m, "drift10_revisit_pct", "{:.2f}")} vs {M(m, "drift10_other_pct", "{:.2f}")}'
                                    for m in methods) + '.']
    for m in methods:
        if m == ref:
            continue
        L += ['', f'## 5 Per mission: {m} vs {ref}', '',
              'Tag: "gap scoring" = loses on B but wins on S (own factors across in-segment gaps); else the dominant '
              'cause where the method loses on tier-B ATE (gaps = B-O, tilt = Oc-(Oc+GT tilt), '
              f'yaw = Oc-(Oc+GT yaw), translation = (Oc+GT rot) minus {ref}\'s O: what is left with perfect '
              'rotation).', '',
              f'| mission | path m | revisit 3 m | 20 m | B ATE | {ref} B | S ATE | O ATE | {ref} O | Oc+tilt | Oc+yaw | '
              f'Oc+rot | A trans 0.1 s mm | {ref} | cov | seg cov | {ref} cov | tilt max ° | tag |', '|' + '---|' * 19]
        tags = {}
        for r in sorted((r for r in res if r['method'] == m), key=lambda r: r['mission']):
            rr = next((q for q in res if q['method'] == ref and q['mission'] == r['mission']), None)
            g = rr or {}
            tag = r.get('cause', '-')
            tags[tag] = tags.get(tag, 0) + 1
            L.append(f'| {r["mission"]} | {r["gt_path_m"]:.0f} | {fmt(r["revisit_share"], "{:.2f}")} | '
                     f'{fmt(r.get("revisit_share_r20", NAN), "{:.2f}")} | '
                     f'{fmt(r["B_ate_m"])} | {fmt(g.get("B_ate_m", NAN))} | {fmt(r["S_ate_m"])} | {fmt(r["O_ate_m"])} | '
                     f'{fmt(g.get("O_ate_m", NAN))} | {fmt(r["O_tiltcorr_ate_m"])} | {fmt(r["O_yawcorr_ate_m"])} | '
                     f'{fmt(r["O_rotcorr_ate_m"])} | {fmt(r["A01_trans_rms_mm"], "{:.1f}")} | '
                     f'{fmt(g.get("A01_trans_rms_mm", NAN), "{:.1f}")} | {fmt(r["A01_coverage"])} | '
                     f'{fmt(r["seg_coverage"])} | '
                     f'{fmt(g.get("A01_coverage", NAN))} | {fmt(r["tilt_err_max_deg"], "{:.1f}")} | {tag} |')
        L += ['', 'Tags: ' + ', '.join(f'{k} {v}' for k, v in sorted(tags.items(), key=lambda x: -x[1])) + '.']
        cs = [r['cause_parts'] for r in res if r['method'] == m and r.get('cause_parts')]
        if cs:
            L += ['Contributions [m], median / mean over missions (mean without diverged): ' + ', '.join(
                f'{k} {fmt(med([c[k] for c in cs]))} / {fmt(float(np.mean([c[k] for c in cs if math.isfinite(c[k])])))}'
                for k in cs[0]) + '.']
    L += ['', 'Plots: ' + ', '.join(f'`{f}`' for f in files), '']
    os.makedirs(os.path.dirname(os.path.abspath(md_path)), exist_ok=True)
    with open(md_path, 'w') as f:
        f.write('\n'.join(L) + '\n')


# ------------------------------------------------------------------ main
def load_extra(root, mission, method, summary_dir):
    p = os.path.join(root, mission, f'{method}.extra.json')
    if not os.path.exists(p) and summary_dir and method == 'stride':
        p = os.path.join(summary_dir, f'{mission}.d', f'{mission}.summary.json')
    if os.path.exists(p):
        try:
            with open(p) as f:
                return json.load(f)
        except (OSError, ValueError):
            return None
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('root')
    ap.add_argument('--methods', default='stride,stride_debug_odom,fastlio2')
    ap.add_argument('--ref', default='fastlio2')
    ap.add_argument('--missions', nargs='*')
    ap.add_argument('--summary-dir', help='DIR/<m>.d/<m>.summary.json (lo_replay) when ROOT has no stride.extra.json')
    ap.add_argument('--out', default='data/grandtour/lio/diag')
    ap.add_argument('--md', default='data/grandtour/lio/DIAGNOSIS.md')
    a = ap.parse_args()
    methods = [m for m in a.methods.split(',') if m]
    t_start = time.time()
    if a.missions:
        missions = a.missions
    else:
        missions = sorted(os.path.basename(os.path.dirname(p)) for p in glob.glob(os.path.join(a.root, '*', 'gt.tum')))
        missions = [m for m in missions if m not in EXCLUDED]
    os.makedirs(a.out, exist_ok=True)
    res, ivs_all, skipped = [], {}, []
    for mi in missions:
        d = os.path.join(a.root, mi)
        if not os.path.exists(os.path.join(d, 'gt.tum')):
            skipped.append(f'{mi}: no gt.tum')
            continue
        t0 = time.time()
        M = Mission(d)
        if not M.bridge:
            skipped.append(f'{mi}: no bridge.tum (tier B uses GT motion)')
        for k in HORIZONS:
            setattr(M, f'f{k}', M.interval_features(k))
        gvalid = M.gv
        rshare = float(M.revisit[gvalid].mean())
        rwide = {f'revisit_share_r{rad:g}': float(v[gvalid].mean()) for rad, v in M.revisit_wide.items()}
        ivs_all[mi] = {}
        raw_ivs = {}
        for m in methods:
            out = analyse(M, m, load_extra(a.root, mi, m, a.summary_dir))
            if out is None:
                skipped.append(f'{mi}/{m}: no trajectory')
                continue
            r, ivs = out
            r['revisit_share'] = rshare
            r['revisit_share_r3'] = rshare
            r.update(rwide)
            r['diverged'] = bool(not r['B_ate_m'] <= DIVERGED_M)
            raw_ivs[m] = (r, ivs)
            res.append(r)
            if not r['diverged']:       # pooled condition stats: typical behaviour, not blow-ups
                ivs_all[mi][m] = ivs
        if a.ref in raw_ivs:            # long horizons on the intervals both a method and the ref cover
            rr_, iv_ref = raw_ivs[a.ref]
            for m, (r_, iv) in raw_ivs.items():
                if m == a.ref:
                    continue
                for tag in ('A1', 'A10', 'A30', 'A60'):
                    ok_m, et_m = iv[f'raw_{tag}']
                    ok_r, et_r = iv_ref[f'raw_{tag}']
                    c = ok_m & ok_r
                    if c.sum() >= 20:
                        r_[f'{tag}_common_rms_mm'] = float(np.sqrt(np.mean(et_m[c] ** 2)) * 1000)
                        r_[f'{tag}_ref_common_rms_mm'] = float(np.sqrt(np.mean(et_r[c] ** 2)) * 1000)
        for m, (r_, iv) in raw_ivs.items():
            for k_ in [k_ for k_ in iv if k_.startswith('raw_')]:
                del iv[k_]
        print(f'{mi}: {time.time() - t0:.1f} s, revisit {rshare:.2f}, ' +
              ', '.join(f'{r["method"]} B {r["B_ate_m"]:.3f} O {r["O_ate_m"]:.3f} O+tilt {r["O_tiltcorr_ate_m"]:.3f}'
                        for r in res if r['mission'] == mi), flush=True)
    if not res:
        sys.exit('nothing to analyse')
    # causes
    for r in res:
        if r['method'] == a.ref:
            continue
        rr = next((q for q in res if q['method'] == a.ref and q['mission'] == r['mission']), None)
        if rr is not None and (rr['diverged'] or r['diverged']):
            r['cause'], r['cause_parts'] = ('win (ref diverged)' if rr['diverged'] else 'diverged'), {}
        else:
            r['cause'], r['cause_parts'] = cause_tag(r, rr)
    # revisit correlation, per revisit radius
    corr = {}
    for m in methods:
        if m == a.ref:
            continue
        for rad in REVISIT_RADII:
            xs, yo, yb, yr = [], [], [], []
            for r in res:
                if r['method'] != m:
                    continue
                rr = next((q for q in res if q['method'] == a.ref and q['mission'] == r['mission']), None)
                if rr is None or r['diverged'] or rr['diverged']:
                    continue
                xs.append(r[f'revisit_share_r{rad:g}'])
                yo.append(r['O_ate_m'] - rr['O_ate_m'])
                yb.append(r['B_ate_m'] - rr['B_ate_m'])
                yr.append(math.log(max(r['O_ate_m'], 1e-6) / max(rr['O_ate_m'], 1e-6)))
            if len(xs) >= 5:
                c = {'n': len(xs), 'radius_m': rad, 'share_median': float(np.median(xs))}
                for tag, y in (('O', yo), ('B', yb), ('ratio', yr)):
                    sp = spearmanr(xs, y)
                    c[f'rho_{tag}'], c[f'p_{tag}'] = float(sp.statistic), float(sp.pvalue)
                corr[f'{m}@r{rad:g}'] = c
    cond01 = bin_table(ivs_all, methods, a.ref, 'A01')
    cond1 = bin_table(ivs_all, methods, a.ref, 'A1')
    files = plots(a.out, res, methods, a.ref, cond01)
    with open(os.path.join(a.out, 'diagnosis.json'), 'w') as f:
        json.dump({'root': a.root, 'methods': methods, 'ref': a.ref, 'missions': missions, 'skipped': skipped,
                   'per_mission': res, 'conditions_0.1s': cond01, 'conditions_1s': cond1,
                   'revisit_correlation': corr}, f, indent=1, default=float)
    report(a.md, a.out, a.root, res, methods, a.ref, cond01, cond1, corr, skipped, files,
           sorted({r['mission'] for r in res}))
    print(f'wrote {a.md}, {a.out}/diagnosis.json, {len(files)} plots in {time.time() - t_start:.0f} s')
    return 0


if __name__ == '__main__':
    sys.exit(main())
