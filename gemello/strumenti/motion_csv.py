#!/usr/bin/env python3
"""Robot motion as CSV, the same columns and definitions for the KUKA (lab run record) and the FR3 (grasp_sim replay of the same
person), 13/11/2026 (the user: "in the CSVs of every run the joint states, the jerk and what I need to judge whether the motion is
fluid, and how the gripper goes down: for the real KUKA and for the FR3 given the same inputs").

  motion.csv    at the joint states' own rate (KUKA 250 Hz; 13/11, the user: "why only 100 Hz?"): t, phase, step (approach / descent / close / lift / other), joints q / qd / qdd, TCP x y z, speed, acc, jerk
                (norms) and their components, tool tilt from the vertical, palm x y z, TCP - palm distance (horizontal and height),
                gripper (KUKA: armed 1 / fired 0; FR3: finger width [m])
  segments.csv  one row per approach (KUKA CONFIRM/FOLLOW -> DESCEND, FR3 PREGRASP -> APPROACH) and per descent (KUKA DESCEND ->
                PUSH, FR3 APPROACH -> CLOSE): duration, path, displacement, straightness (path / displacement), peak and mean speed,
                acc rms and max, jerk p95 and max, speed peaks (bells), reversals, log dimensionless jerk (LDJ, Balasubramanian et al.
                2015, closer to 0 = smoother), tool rotation travelled, joint travel, tilt from the vertical (start / median / max),
                delay of the TCP on the palm in the plane (best shift 0-1.5 s) and the error left after it, outcome text
Derivatives: positions resampled on a uniform grid at the joint states' median rate, each derivative smoothed with a 20 ms moving
average (5 samples at 250 Hz; the 10/11 comparison used 5 samples at 100 Hz = 50 ms: jerk is a little higher with the shorter window).
Needs numpy and pinocchio (franka_ros2 container).
"""
import csv

import numpy as np
import pinocchio as pin

STEP_OF = {'CONFIRM': 'approach', 'FOLLOW': 'approach', 'PREGRASP': 'approach', 'DESCEND': 'descent', 'APPROACH': 'descent',
           'PUSH': 'close', 'GRIP': 'close', 'CLOSE': 'close', 'HOLD': 'close', 'LIFT': 'lift', 'RETREAT': 'lift'}
SEGMENTS = {'kuka': (('CONFIRM', 'FOLLOW'), 'DESCEND', ('PUSH', 'GRIP')), 'franka': (('PREGRASP',), 'APPROACH', ('CLOSE', 'HOLD'))}
DT = 0.01        # default grid step [s]; build() uses the joint states' own rate
SMOOTH_S = 0.02  # moving average of every derivative [s]


class Kin:
    def __init__(self, urdf_path, tcp_frame, joint_names):
        txt = open(urdf_path).read()
        self.model = pin.buildModelFromXML(txt)
        self.data = self.model.createData()
        self.fid = self.model.getFrameId(tcp_frame)
        self.idx = [self.model.joints[self.model.getJointId(n)].idx_q for n in joint_names]

    def fk(self, q):
        qq = pin.neutral(self.model)
        qq[self.idx] = q
        pin.forwardKinematics(self.model, self.data, qq)
        pin.updateFramePlacements(self.model, self.data)
        M = self.data.oMf[self.fid]
        return M.translation.copy(), M.rotation.copy()


def _sm(X, k=None):
    k = k or max(1, int(round(SMOOTH_S / DT)))
    w = np.ones(k) / k
    return np.array([np.convolve(X[:, i], w, 'same') for i in range(X.shape[1])]).T


def phase_at(t, ph_t, ph):
    i = np.searchsorted(ph_t, t, side='right') - 1
    return np.where(i >= 0, np.asarray(ph, dtype=object)[np.clip(i, 0, len(ph) - 1)], 'START')


def build(js_t, Q, kin, ph_t, ph, palm=None, grip=None):
    """js_t (n), Q (n x dof) joint positions; palm (t, xyz) or None; grip (t, value) or None. Returns a dict of 100 Hz arrays."""
    global DT
    o = np.argsort(js_t)
    js_t, Q = np.asarray(js_t)[o], np.asarray(Q)[o]
    d = np.diff(js_t)
    DT = float(np.clip(np.median(d[d > 0]), 0.001, 0.02)) if (d > 0).any() else 0.01  # the joint states' own rate (KUKA 4 ms)
    t = np.arange(js_t[0], js_t[-1], DT)
    Qi = np.array([np.interp(t, js_t, Q[:, j]) for j in range(Q.shape[1])]).T
    Qd = _sm(np.gradient(Qi, DT, axis=0))
    Qdd = _sm(np.gradient(Qd, DT, axis=0))
    PR = [kin.fk(q) for q in Qi]
    P = np.array([p for p, _ in PR])
    tilt = np.array([np.degrees(np.arccos(np.clip(abs(R[:, 2] @ np.array([0.0, 0.0, -1.0])), 0.0, 1.0))) for _, R in PR])
    rot = np.r_[0.0, [np.degrees(np.arccos(np.clip((np.trace(PR[i][1].T @ PR[i + 1][1]) - 1) / 2, -1, 1))) for i in range(len(PR) - 1)]]
    v = _sm(np.gradient(P, DT, axis=0))
    a = _sm(np.gradient(v, DT, axis=0))
    j = _sm(np.gradient(a, DT, axis=0))
    out = dict(t=t, phase=phase_at(t, ph_t, ph), q=Qi, qd=Qd, qdd=Qdd, p=P, v=v, a=a, j=j, tilt=tilt, rot=rot)
    out['step'] = np.array([STEP_OF.get(str(x).split('|')[0], 'other') for x in out['phase']], dtype=object)
    if palm is not None and len(palm):
        palm = np.asarray(palm)[np.argsort(np.asarray(palm)[:, 0])]
        ok = (t >= palm[0, 0]) & (t <= palm[-1, 0])
        H = np.full((len(t), 3), np.nan)
        H[ok] = np.array([np.interp(t[ok], palm[:, 0], palm[:, k]) for k in (1, 2, 3)]).T
        out['palm'] = H
    if grip is not None and len(grip):
        grip = np.asarray(grip)[np.argsort(np.asarray(grip)[:, 0])]
        idx = np.clip(np.searchsorted(grip[:, 0], t, side='right') - 1, 0, len(grip) - 1)
        out['grip'] = np.where(t >= grip[0, 0], grip[idx, 1], np.nan)
    return out


def write_motion(path, M, joint_names, grip_name='gripper'):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        cols = (['t', 'phase', 'step'] + [f'q_{n}' for n in joint_names] + [f'qd_{n}' for n in joint_names] + [f'qdd_{n}' for n in joint_names]
                + ['tcp_x', 'tcp_y', 'tcp_z', 'tcp_vx', 'tcp_vy', 'tcp_vz', 'tcp_speed', 'tcp_ax', 'tcp_ay', 'tcp_az', 'tcp_acc',
                   'tcp_jx', 'tcp_jy', 'tcp_jz', 'tcp_jerk', 'tilt_deg', 'palm_x', 'palm_y', 'palm_z', 'tcp_palm_xy', 'tcp_palm_dz', grip_name])
        w.writerow(cols)
        n = len(M['t'])
        H = M.get('palm', np.full((n, 3), np.nan))
        G = M.get('grip', np.full(n, np.nan))
        for i in range(n):
            p, v, a, jj = M['p'][i], M['v'][i], M['a'][i], M['j'][i]
            h = H[i]
            dxy = float(np.linalg.norm(p[:2] - h[:2])) if np.isfinite(h).all() else np.nan
            dz = float(p[2] - h[2]) if np.isfinite(h).all() else np.nan
            row = ([f'{M["t"][i]:.4f}', str(M['phase'][i]).split('|')[0], M['step'][i]] + [f'{x:.5f}' for x in M['q'][i]]
                   + [f'{x:.4f}' for x in M['qd'][i]] + [f'{x:.3f}' for x in M['qdd'][i]]
                   + [f'{x:.4f}' for x in p] + [f'{x:.4f}' for x in v] + [f'{np.linalg.norm(v):.4f}'] + [f'{x:.3f}' for x in a]
                   + [f'{np.linalg.norm(a):.3f}'] + [f'{x:.2f}' for x in jj] + [f'{np.linalg.norm(jj):.2f}', f'{M["tilt"][i]:.2f}']
                   + [f'{x:.4f}' for x in h] + [f'{dxy:.4f}', f'{dz:.4f}', f'{G[i]:.4f}'])
            w.writerow(row)


def _metrics(M, k0, k1):
    sl = slice(k0, k1)
    t = M['t'][sl]
    if len(t) < 20 or t[-1] - t[0] < 0.3:
        return None
    P, v, a, j = M['p'][sl], M['v'][sl], M['a'][sl], M['j'][sl]
    sp = np.linalg.norm(v, axis=1)
    path = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    disp = float(np.linalg.norm(P[-1] - P[0]))
    D = float(t[-1] - t[0])
    h = max(1, int(round(0.05 / DT)))  # a speed peak: the maximum over +-50 ms
    pk = sum(1 for s in range(h, len(t) - h) if sp[s] == sp[s - h:s + h + 1].max() and sp[s] > 0.3 * sp.max())
    b = max(1, int(round(0.1 / DT)))  # a reversal: the velocity turned more than 120 deg within 0.1 s
    rev = sum(1 for s in range(b, len(t)) if sp[s] > 0.03 and sp[s - b] > 0.03 and v[s] @ v[s - b] < -0.5 * sp[s] * sp[s - b])
    ldj = -np.log(max(np.sum(np.sum(j ** 2, 1)) * DT * D ** 3 / max(sp.max(), 1e-6) ** 2, 1e-12))
    r = dict(duration_s=D, path_m=path, displacement_m=disp, straightness=path / max(disp, 1e-3), speed_max=float(sp.max()),
             speed_mean=path / D, acc_rms=float(np.sqrt(np.mean(np.sum(a ** 2, 1)))), acc_max=float(np.linalg.norm(a, axis=1).max()),
             jerk_p95=float(np.percentile(np.linalg.norm(j, axis=1), 95)), jerk_max=float(np.linalg.norm(j, axis=1).max()),
             speed_peaks=pk, reversals=rev, ldj=float(ldj), tool_rotation_deg=float(M['rot'][sl].sum()),
             joint_travel_rad=float(np.abs(np.diff(M['q'][sl], axis=0)).sum()), tilt_start_deg=float(M['tilt'][k0]),
             tilt_median_deg=float(np.median(M['tilt'][sl])), tilt_max_deg=float(M['tilt'][sl].max()))
    if 'palm' in M:
        H = M['palm'][sl]
        ok = np.isfinite(H).all(1)
        if ok.sum() > 50:
            dH, dP = H[ok, :2] - H[ok, :2].mean(0), P[ok, :2] - P[ok, :2].mean(0)
            if np.std(dH) >= 0.005:
                n_lag = int(round(1.5 / DT))
                err = [np.linalg.norm(dH[:len(dH) - L] - dP[L:], axis=1).mean() for L in range(0, min(n_lag, len(dH) - 10), max(1, int(round(0.01 / DT))))]
                err = np.array(err)
                L = int(np.argmin(err))
                r.update(delay_on_palm_ms=1000 * L * max(1, int(round(0.01 / DT))) * DT, error_after_delay_cm=100 * float(err[L]))
    return r


def segments(M, robot, notes=None):
    """Rows for segments.csv. notes: list of (t, text) attached to the descent that contains t (e.g. 'fired: pushed 1.2 cm')."""
    start, desc, end = SEGMENTS[robot]
    ph = np.array([str(x).split('|')[0] for x in M['phase']])
    t = M['t']
    rows, k, n = [], 0, len(t)
    while k < n:
        if ph[k] in start:
            k1 = k
            while k1 < n and ph[k1] in start:
                k1 += 1
            r = _metrics(M, k, k1)
            nxt = ph[k1] if k1 < n else 'END'
            if r:
                rows.append(dict(robot=robot, segment='approach', t_start=round(float(t[k]), 2), next_phase=nxt, **r))
            if nxt == desc:
                k2 = k1
                while k2 < n and ph[k2] == desc:
                    k2 += 1
                r = _metrics(M, k1, k2)
                after = ph[k2] if k2 < n else 'END'
                if r:
                    txt = '; '.join(x for tt, x in (notes or []) if t[k1] <= tt <= t[min(k2 + 300, n - 1)])
                    rows.append(dict(robot=robot, segment='descent', t_start=round(float(t[k1]), 2), next_phase=after, outcome=txt, **r))
                k = k2
            else:
                k = k1
        else:
            k += 1
    return rows


def write_segments(path, rows):
    keys = ['robot', 'segment', 't_start', 'next_phase', 'duration_s', 'path_m', 'displacement_m', 'straightness', 'speed_max',
            'speed_mean', 'acc_rms', 'acc_max', 'jerk_p95', 'jerk_max', 'speed_peaks', 'reversals', 'ldj', 'tool_rotation_deg',
            'joint_travel_rad', 'tilt_start_deg', 'tilt_median_deg', 'tilt_max_deg', 'delay_on_palm_ms', 'error_after_delay_cm', 'outcome']
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for r in rows:
            w.writerow({k: (f'{v:.4g}' if isinstance(v, float) else v) for k, v in r.items()})


def summary_lines(rows, robot):
    out = []
    for seg in ('approach', 'descent'):
        R = [r for r in rows if r['segment'] == seg]
        if not R:
            continue
        med = lambda k: np.median([r[k] for r in R if k in r]) if any(k in r for r in R) else float('nan')
        out.append(f'| {robot} | {seg} | {len(R)} | {med("duration_s"):.2f} | {med("speed_max"):.3f} | {med("acc_rms"):.2f} | '
                   f'{med("jerk_p95"):.1f} | {med("speed_peaks"):.0f} | {med("ldj"):.1f} | {med("straightness"):.2f} | '
                   f'{med("tilt_median_deg"):.1f} | {med("delay_on_palm_ms"):.0f} |')
    return out


SUMMARY_HEAD = ['| robot | segment | n | duration s | speed max m/s | acc rms m/s2 | jerk p95 m/s3 | speed peaks | LDJ | straightness | '
                'tilt median deg | delay on palm ms |', '|---|---|---|---|---|---|---|---|---|---|---|---|']
