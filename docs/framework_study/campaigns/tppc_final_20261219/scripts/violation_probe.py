#!/usr/bin/env python3
"""TPPC final campaign, plan §7.1: what the logs say around a cell's truth-minimum clearance. IN THE CONTAINER.

Window [t_min - 2.0 s, t_min + 0.5 s] around the episode's truth minimum (whole arm). Per QP tick of the study log:
  - truth: min gap (any CP) and the CP that attains it; the truth gap of the CP TPPC/the filter ranks closest
  - perception: that CP's perceived gap d̂ = |p - o| - offset; d_obstacle_min (perceived min over all rows); capture
    and receipt ages of the distance message; tracked obstacle velocity v_o vs the truth velocity
  - prediction: ĥ (preview minimum, recomputed with tppc.predict_conflict from the logged geom / preview) and h_now
  - QP: level, obstacle slack s_obs, circulation weight w and slack s_c (if any)
  - commanded vs executed joint acceleration (bag: /qddot_safe vs differentiated joint_states)
Paired fixed-state solves (cells with a circulation row only), at every 5th engaged tick in [t_min - 1.0, t_min]:
the same QP with the row ON (as logged) and OFF: change of the TPPC CP's mapped normal acceleration n̂ᵀJ_pΔq̈, the
most negative change over all obstacle rows aᵢᵀΔq̈ (a push toward an obstacle somewhere), Δs_obs.
usage: violation_probe.py <cell_dir> <out.json> [--r_o 0.05 --h_e 0.10]
"""
import json, pickle, sys
import numpy as np
import osqp
import scipy.sparse as sp
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState

from franka_experiments.utils import tppc as v0
from franka_experiments.utils import tppc_qp as tq
from franka_experiments.utils.cbf_qp_assembly import build_osqp_A, build_osqp_bounds
from franka_experiments.utils.cbf_state_rows import G_OBS
from franka_experiments.utils.cbf_diagnostics import STATUS_FIELDS

NV, NS = 7, 7
D_SAFE = 0.10
TOL = dict(eps_abs=1e-9, eps_rel=1e-9, max_iter=200000, polish=True, verbose=False)
cell, outp = sys.argv[1].rstrip('/'), sys.argv[2]
r_o = float(sys.argv[sys.argv.index('--r_o') + 1]) if '--r_o' in sys.argv else 0.05
h_e = float(sys.argv[sys.argv.index('--h_e') + 1]) if '--h_e' in sys.argv else 0.10
ep = json.load(open(cell + '/run_manifest_sim.json'))['episode']
T0, T1 = ep['t_start_sim'], ep['t_end_sim']

z = np.load(cell + '/truth.npz', allow_pickle=True)
tt = z['t']; lab = list(z['labels'])
inep = (tt >= T0 + 0.2) & (tt <= T1)
G = z['gap'][inep].reshape(inep.sum(), len(lab), -1).min(2)          # (N, ncp) min over obstacles
tz = tt[inep]
k_min = int(np.argmin(G.min(1)))
t_min = float(tz[k_min]); cp_min = lab[int(np.argmin(G[k_min]))]
Vtruth = z['v'][inep][:, 0]
W0, W1 = t_min - 2.0, t_min + 0.5


def truth_gap(label, t):
    if label not in lab:
        return float('nan')
    return float(np.interp(t, tz, G[:, lab.index(label)]))


# ── bag: status ages + commanded / executed acceleration ──────────────────────────────────────────────────────
def bag(topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=cell + '/bag', storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    out = {k: [] for k in topics}
    while r.has_next():
        name, d, t = r.read_next()
        if W0 - 0.2 <= t * 1e-9 <= W1 + 0.2:
            out[name].append((t * 1e-9, deserialize_message(d, topics[name])))
    return out


B = bag({'/NS_1/cbf_status': Float64MultiArray, '/NS_1/qddot_safe': Float64MultiArray,
         '/NS_1/franka/joint_states': JointState})
F = {n: i for i, n in enumerate(STATUS_FIELDS)}
St = np.array([[tb] + list(m.data[:len(STATUS_FIELDS)]) for tb, m in B['/NS_1/cbf_status']
               if len(m.data) >= len(STATUS_FIELDS)])
scol = lambda n: St[:, 1 + F[n]]
qs = np.array([[tb] + list(m.data[:7]) for tb, m in B['/NS_1/qddot_safe']])
names = [f'fr3_joint{i}' for i in range(1, 8)]
JT, JV = [], []
for tb, m in B['/NS_1/franka/joint_states']:
    if len(m.velocity) >= 7:
        idx = [list(m.name).index(n) for n in names]
        JT.append(tb); JV.append([m.velocity[k] for k in idx])
JT, JV = np.array(JT), np.array(JV)
acc = {}
if len(qs) > 5 and len(JT) > 5:
    tq_ = qs[:, 0]; keep = (tq_ + 0.01 <= JT[-1]) & (tq_ >= JT[0]); tq_ = tq_[keep]; qd = qs[keep, 1:]
    va = np.stack([np.interp(tq_, JT, JV[:, k]) for k in range(7)], 1)
    vb = np.stack([np.interp(tq_ + 0.01, JT, JV[:, k]) for k in range(7)], 1)
    err = np.linalg.norm((vb - va) / 0.01 - qd, axis=1)
    near = np.abs(tq_ - t_min) <= 0.5
    acc = dict(exec_err_rms_window=float(np.sqrt(np.mean(err ** 2))), exec_err_rms_last_0p5s=float(
        np.sqrt(np.mean(err[near] ** 2))) if near.any() else None, req_norm_max_window=float(
        np.linalg.norm(qd, axis=1).max()))

# ── study log ─────────────────────────────────────────────────────────────────────────────────────────────────
hdr, ticks = None, []
with open(cell + '/tppc_study.pkl', 'rb') as fh:
    while True:
        try:
            r = pickle.load(fh)
        except (EOFError, pickle.UnpicklingError):
            break
        if r.get('kind') == 'header':
            hdr = r
        elif W0 <= r['t'] <= W1:
            ticks.append(r)
rows = []
for r in ticks:
    g, prev = r.get('geom'), r.get('prev')
    d = dict(t=round(r['t'] - T0, 3), dt_to_min=round(r['t'] - t_min, 3), level=int(r['level']),
             truth_min=round(float(np.interp(r['t'], tz, G.min(1))), 4))
    if g is not None and np.isfinite(g[0]):
        h_bar, Jp, n, lbl, p, o, v_o, off = g
        d_hat = float(np.linalg.norm(np.asarray(p) - np.asarray(o))) - float(off)
        tg_ = truth_gap(lbl, r['t'])
        vtr = np.array([np.interp(r['t'], tz, Vtruth[:, k]) for k in range(3)])
        d.update(cp=lbl, h_bar=round(float(h_bar), 4), d_hat=round(d_hat, 4), truth_gap_cp=round(tg_, 4),
                 perc_err_cp=round(d_hat - tg_, 4),
                 v_o=None if v_o is None else [round(float(x), 3) for x in v_o], v_truth=[round(float(x), 3) for x in vtr],
                 v_err=None if v_o is None else round(float(np.linalg.norm(np.asarray(v_o) - vtr)), 3))
        if prev is not None:
            nn = np.asarray(n, float) / max(np.linalg.norm(n), 1e-12)
            hh, _k, _rg = v0.predict_conflict(prev, np.asarray(p, float), np.asarray(o, float), nn,
                                             np.zeros(3) if v_o is None else np.asarray(v_o, float), r_o, off, D_SAFE, h_e)
            d.update(h_pred=round(float(hh), 4), h_now=round(d_hat - D_SAFE, 4))
    if r.get('x') is not None and r['level'] == 0:
        d['s_obs'] = round(float(r['x'][NV + G_OBS]), 5)
    td = r.get('tdiag') or {}
    d['w'] = round(float(td.get('w', 0.0)), 3)
    cs = r.get('circ_sol') or {}
    if cs.get('s_c') is not None and np.isfinite(cs.get('s_c', np.nan)):
        d['s_c'] = round(float(cs['s_c']), 4)
    if len(St):
        j = int(np.clip(np.searchsorted(St[:, 0], r['t']), 0, len(St) - 1))
        d.update(d_obstacle_min=round(float(scol('d_obstacle_min')[j]), 4),
                 capture_age_s=round(float(scol('distance_capture_age_s')[j]), 4),
                 receipt_age_s=round(float(scol('distance_receipt_age_s')[j]), 4))
    rows.append(d)

# ── paired solves (circulation-row cells) ─────────────────────────────────────────────────────────────────────
paired = []
circ_rows = [r for r in ticks if r.get('circ') is not None and r['level'] == 0 and t_min - 1.0 <= r['t'] <= t_min]
if circ_rows and (circ_rows[0].get('circ_sol') or {}).get('mode') in ('row', 'row_task'):
    rho = circ_rows[0]['circ_sol']['rho']
    Pd = hdr['P_diag']
    P_fam = sp.diags(Pd).tocsc()
    P_row, _ = tq.objective_row(P_fam, np.zeros(NV + NS), rho)

    def solve(P, q, Gm, h, lb, ub, nsl):
        l, u = build_osqp_bounds(Gm, h, lb, ub)
        pr = osqp.OSQP(); pr.setup(P=P, q=q, A=build_osqp_A(Gm, NV, nsl), l=l, u=u, **TOL)
        rs = pr.solve()
        return rs.x.copy(), int(rs.info.status_val)

    for r in circ_rows[::5]:
        ci = r['circ']; nc = r['n_c']
        Gm = np.array(r['G'], float) if nc else None
        h = r['h'] if nc else None
        x_off, s0 = solve(P_fam, r['qvec'], Gm, h, r['box_lb'], r['box_ub'], NS)
        a_, b_ = tq.row_coeffs(ci['c'], ci['r'], ci['w'])
        G2, h2 = tq.augment_row(Gm, h, NV + NS, NV, a_, b_)
        x_on, s1 = solve(P_row, np.append(r['qvec'], 0.0), G2, h2, np.append(r['box_lb'], 0.0),
                         np.append(r['box_ub'], np.inf), NS + 1)
        dq = x_on[:NV] - x_off[:NV]
        g = r['geom']; Jp = g[1]; n = np.asarray(g[2], float); n /= np.linalg.norm(n)
        obs = np.flatnonzero(np.asarray(r['group']) == G_OBS) if nc else np.zeros(0, int)
        # a family row is  -aᵢᵀq̈ - mᵢ s ≤ hᵢ  (OSQP form, G x ≤ h); the barrier's normal acceleration is aᵢᵀq̈ = -G[i, :NV]q̈
        an = [-float(Gm[i, :NV] @ dq) for i in obs]
        a = Jp.T @ n; c = ci['c']
        paired.append(dict(t=round(r['t'] - T0, 3), w=round(float(ci['w']), 3), status=[s0, s1],
                           dn_tppc_cp=round(float(n @ Jp @ dq), 4), dn_obs_rows_min=round(min(an), 4) if an else None,
                           dn_obs_rows_max=round(max(an), 4) if an else None,
                           d_s_obs=round(float(x_on[NV + G_OBS] - x_off[NV + G_OBS]), 5),
                           s_obs_off=round(float(x_off[NV + G_OBS]), 5), s_obs_on=round(float(x_on[NV + G_OBS]), 5),
                           kappa=round(float(c @ a / max(np.linalg.norm(c) * np.linalg.norm(a), 1e-12)), 3),
                           repro_err=round(float(np.max(np.abs(x_on[:NV] - r['qdd_safe']))), 5)))

pe = [x['perc_err_cp'] for x in rows if 'perc_err_cp' in x and np.isfinite(x['perc_err_cp'])]
last = [x for x in rows if abs(x['dt_to_min']) <= 0.3 and 'perc_err_cp' in x]
out = dict(cell=cell.split('/')[-1], t_min=round(t_min - T0, 3), truth_min_gap=round(float(G[k_min].min()), 4),
           cp_at_min=cp_min, window=[round(W0 - T0, 2), round(W1 - T0, 2)],
           summary=dict(
               tppc_cp_labels_near_min=sorted({x.get('cp') for x in last if x.get('cp')}),
               perc_err_cp_near_min=dict(min=min((x['perc_err_cp'] for x in last), default=None),
                                         max=max((x['perc_err_cp'] for x in last), default=None)),
               v_err_near_min_max=max((x['v_err'] for x in last if x.get('v_err') is not None), default=None),
               s_obs_max_window=max((x.get('s_obs', 0.0) for x in rows), default=None),
               capture_age_max_near_min=max((x.get('capture_age_s', 0.0) for x in last), default=None),
               h_pred_min_window=min((x['h_pred'] for x in rows if 'h_pred' in x), default=None),
               w_at_min=next((x['w'] for x in rows if x['dt_to_min'] >= 0), None),
               d_obstacle_min_near_min=min((x.get('d_obstacle_min', 9) for x in last), default=None),
               perc_err_cp_window=dict(min=min(pe) if pe else None, max=max(pe) if pe else None)),
           accel=acc, ticks=rows, paired=paired)
json.dump(out, open(outp, 'w'), indent=1, default=float)
print(json.dumps({k: out[k] for k in ('cell', 't_min', 'truth_min_gap', 'cp_at_min', 'summary')}, default=float))
