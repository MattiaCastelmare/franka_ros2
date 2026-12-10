#!/usr/bin/env python3
"""Motion of the approach to the pregrasp, same metrics for the KUKA (lab bag) and the Franka (full simulation), 10/11.
Segments: from the first motion phase (KUKA: CONFIRM / FOLLOW, Franka: PREGRASP) to the start of the descent (KUKA: DESCEND,
Franka: APPROACH), and the descent itself (to PUSH / CLOSE). TCP by FK (pinocchio) of the logged joints, resampled at 100 Hz.
Per segment: duration, TCP path, straightness (path / displacement), peak and mean speed, acceleration rms, jerk p95
(5-sample smoothing as experiment_logs/replay/metrics.py), reversals of the TCP velocity, tool rotation travelled, joint travel,
and the log dimensionless jerk (Balasubramanian et al., 2015: smoothness, less negative = smoother).
  python3 motion_metrics.py <log.npz> <urdf> <tcp frame> <kuka|franka>"""
import sys

import numpy as np
import pinocchio as pin

z = np.load(sys.argv[1], allow_pickle=True)
model = pin.buildModelFromXML(open(sys.argv[2]).read()) if sys.argv[2].endswith('.urdf') else pin.buildModelFromUrdf(sys.argv[2])
data = model.createData()
fid = model.getFrameId(sys.argv[3])
robot = sys.argv[4]
names = [str(n) for n in z['names']]
js, pt, ph = z['js'], z['ph_t'], [str(p) for p in z['ph']]
back = np.where(np.diff(js[:, 0]) < -1.0)[0]  # the logger outlived the run: a later run restarts the simulation clock
if len(back):
    js = js[:back[0] + 1]
    kb = np.where(np.diff(pt) < -1.0)[0]
    if len(kb):
        pt, ph = pt[:kb[0] + 1], ph[:kb[0] + 1]
qidx = [(model.joints[model.getJointId(n)].idx_q, i + 1) for i, n in enumerate(names) if model.existJointName(n) and 'finger' not in n]
START, DESC, END = (('CONFIRM', 'FOLLOW'), 'DESCEND', 'PUSH') if robot == 'kuka' else ((('CONFIRM', 'FOLLOW'), 'DESCEND', 'GRIP') if robot == 'twin' else (('PREGRASP',), 'APPROACH', 'CLOSE'))   # 10/12: twin = FR3 with the KUKA brain (DESCEND -> GRIP, no push)


def fk(row):
    q = pin.neutral(model)
    for iq, c in qidx:
        q[iq] = row[c]
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    M = data.oMf[fid]
    return M.translation.copy(), M.rotation.copy()


def seg_metrics(t0, t1):
    m = (js[:, 0] >= t0) & (js[:, 0] <= t1)
    if m.sum() < 20 or t1 - t0 < 0.3:
        return None
    T = js[m, 0]
    t = np.arange(T[0], T[-1], 0.01)
    Q = np.array([np.interp(t, T, js[m, c]) for c in range(1, js.shape[1])]).T
    PR = [fk(np.r_[0.0, q]) for q in Q]
    P = np.array([p for p, _ in PR])
    rot = sum(np.degrees(np.arccos(np.clip((np.trace(PR[i][1].T @ PR[i + 1][1]) - 1) / 2, -1, 1))) for i in range(len(PR) - 1))
    k = np.ones(5) / 5
    sm = lambda X: np.array([np.convolve(X[:, i], k, 'same') for i in range(X.shape[1])]).T
    v = sm(np.gradient(P, 0.01, axis=0))
    a = sm(np.gradient(v, 0.01, axis=0))
    j = sm(np.gradient(a, 0.01, axis=0))
    sp = np.linalg.norm(v, axis=1)
    path = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
    disp = float(np.linalg.norm(P[-1] - P[0]))
    rev = sum(1 for s in range(10, len(t)) if sp[s] > 0.03 and sp[s - 10] > 0.03 and v[s] @ v[s - 10] < -0.5 * sp[s] * sp[s - 10])
    # speed peaks: local maxima of the speed above 30 % of the peak (one bell = one movement)
    pk = sum(1 for s in range(5, len(t) - 5) if sp[s] == sp[s - 5:s + 6].max() and sp[s] > 0.3 * sp.max())
    D = t[-1] - t[0]
    ldj = -np.log(max(np.sum(np.sum(j ** 2, 1)) * 0.01 * D ** 3 / max(sp.max(), 1e-6) ** 2, 1e-12))
    dq = np.abs(np.diff(Q, axis=0)).sum(0)
    return dict(dur=D, path=path, disp=disp, straight=path / max(disp, 1e-3), vmax=float(sp.max()), vmean=path / D,
                acc_rms=float(np.sqrt(np.mean(np.sum(a ** 2, 1)))), jerk_p95=float(np.percentile(np.linalg.norm(j, axis=1), 95)),
                rev=rev, peaks=pk, rot=float(rot), joint=float(dq.sum()), ldj=float(ldj))


rows = {'to pregrasp': [], 'descent': []}
i = 0
while i < len(ph):
    if ph[i].split('|')[0] in START:
        j = i
        while j < len(ph) and ph[j].split('|')[0] in START:
            j += 1
        if j < len(ph) and ph[j].split('|')[0] == DESC:
            a = seg_metrics(pt[i], pt[j])
            e = j + 1
            if a:
                rows['to pregrasp'].append(a)
            if e < len(ph) and ph[e].split('|')[0] == END:
                b = seg_metrics(pt[j], pt[e])
                if b:
                    rows['descent'].append(b)
        i = max(j, i + 1)
    else:
        i += 1
for name, rr in rows.items():
    if not rr:
        print(name, 'no segments')
        continue
    med = lambda key: np.median([r[key] for r in rr])
    print(f'{robot} {name}: n {len(rr)} | duration {med("dur"):.2f} s | path {med("path"):.3f} m (displacement {med("disp"):.3f}, straightness {med("straight"):.2f}) | '
          f'speed mean {med("vmean"):.3f} peak {med("vmax"):.3f} m/s | acc rms {med("acc_rms"):.2f} m/s2 | jerk p95 {med("jerk_p95"):.1f} m/s3 | '
          f'reversal samples {med("rev"):.0f} | speed peaks {med("peaks"):.0f} | tool rotation {med("rot"):.0f} deg | joint travel {med("joint"):.2f} rad | LDJ {med("ldj"):.1f}')
