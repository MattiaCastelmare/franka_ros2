#!/usr/bin/env python3
"""TPPC unified campaign: offline analysis of a V3 / V4 / V5 cell's tppc_study.pkl. Runs IN THE CONTAINER.

Per tick (episode window): isolation (QP target = nominal, no bias), engagement w, tangent and its source, demanded
a_des vs achieved Cartesian tangential acceleration t̂ᵀ(J_p q̈_safe + J̇_p q̇), residual e = cᵀq̈ − r, s_c (row modes),
obstacle slack, tangent quality (task / base cosines), switches. Paired fixed-state solves (plan §6): the SAME tick's
QP solved with the formulation OFF (family QP) and ON (row or objective), tight tolerances; the formulation's
incremental tangential effect c(q̈_on − q̈_off) against what it asked for, and whether the HOCBF-only solution
already met the demand (e_off ≥ 0).

usage: circ_analysis.py <cell_dir> <metrics.json> <out_prefix> [--paired N]
"""
import json, pickle, sys

import numpy as np
import osqp
import scipy.sparse as sp

from franka_experiments.utils import tppc_qp as tq
from franka_experiments.utils.cbf_qp_assembly import build_osqp_A, build_osqp_bounds
from franka_experiments.utils.cbf_state_rows import GROUP_NAMES, G_OBS

NV, NS = 7, 7
BASE = np.array([-1.0, 0.0, 0.0])
TOL = dict(eps_abs=1e-9, eps_rel=1e-9, max_iter=200000, polish=True, verbose=False)

cell, mpath, outp = sys.argv[1], sys.argv[2], sys.argv[3]
n_paired = int(sys.argv[sys.argv.index('--paired') + 1]) if '--paired' in sys.argv else 12
t0 = json.load(open(f'{cell}/run_manifest_sim.json'))['episode']['t_start_sim']
M = json.load(open(mpath))
hdr, ticks = None, []
with open(f'{cell}/tppc_study.pkl', 'rb') as fh:
    while True:
        try:
            r = pickle.load(fh)
        except (EOFError, pickle.UnpicklingError):
            break
        (ticks.append(r) if r.get('kind') != 'header' else None)
        if r.get('kind') == 'header':
            hdr = r
Pd = hdr['P_diag']
mode = next((r['circ_sol']['mode'] for r in ticks if r.get('circ_sol')), None)
assert mode in ('row', 'objective', 'row_task'), mode
rho = next(r['circ_sol']['rho'] for r in ticks if r.get('circ_sol'))

keys = ['t', 'w', 'iso_err', 'level', 'active', 'a_des', 'a_ach', 'a_nom', 'resid', 'resid_nom', 's_c', 'slack_obs',
        'vt', 'c_norm', 'task_cos', 'base_cos', 'mt_nom', 'mt_safe', 'mt_dq', 'mn_nom', 'mn_safe', 'hbar', 'flip']
S = {k: np.full(len(ticks), np.nan) for k in keys}
V = {k: np.full((len(ticks), 3), np.nan) for k in ('p_cp', 'n', 't_hat', 'o', 'd_task')}
src = []
prev_t = None
for i, r in enumerate(ticks):
    S['t'][i] = r['t'] - t0
    S['level'][i] = r['level']
    pre, ref, safe = r['pre'], -r['qvec'][:NV], r['qdd_safe']
    S['iso_err'][i] = float(np.max(np.abs(ref - pre)))          # the QP target is the nominal (no bias)
    S['w'][i] = (r['tdiag'] or {}).get('w', 0.0)
    if r['x'] is not None and r['level'] == 0:
        S['slack_obs'][i] = float(r['x'][NV + G_OBS])
    ci, cs = r.get('circ'), (r.get('circ_sol') or {})
    src.append(ci['src'] if ci else '-')
    if ci is None:
        prev_t = None
        continue
    S['active'][i] = 1.0
    c, rr = ci['c'], ci['r']
    S['a_des'][i], S['vt'][i], S['c_norm'][i] = ci['a_des'], ci['vt'], ci['c_norm']
    S['a_ach'][i] = float(c @ safe) + ci['jdt']
    S['a_nom'][i] = float(c @ pre) + ci['jdt']
    S['resid'][i] = float(c @ safe - rr)
    S['resid_nom'][i] = float(c @ pre - rr)
    S['s_c'][i] = cs.get('s_c', np.nan)
    g = r['geom']
    h_bar, Jp, n, lbl, p, o, v_o, off = g
    n = np.asarray(n, float); n /= max(np.linalg.norm(n), 1e-12)
    th = ci['t']
    V['p_cp'][i], V['n'][i], V['t_hat'][i], V['o'][i] = p, n, th, o
    S['hbar'][i] = h_bar
    S['mt_nom'][i], S['mt_safe'][i] = float(th @ Jp @ pre), float(th @ Jp @ safe)
    S['mt_dq'][i] = float(th @ Jp @ (safe - pre))
    S['mn_nom'][i], S['mn_safe'][i] = float(n @ Jp @ pre), float(n @ Jp @ safe)
    d = tq.task_direction(r['prev']) if r['prev'] is not None else None
    if d is not None:
        S['task_cos'][i] = float(th @ d); V['d_task'][i] = d
    S['base_cos'][i] = float(th @ BASE)
    if prev_t is not None:
        S['flip'][i] = float(th @ prev_t < 0.0)
    prev_t = th

t = S['t']
ep = (t >= 0) & (t <= 30.5)
src = np.array(src)
act = ep & (S['active'] == 1)


def stats(x):
    x = x[np.isfinite(x)]
    return dict(n=int(len(x)), mean=float(x.mean()) if len(x) else None, median=float(np.median(x)) if len(x) else None,
                p10=float(np.percentile(x, 10)) if len(x) else None, p90=float(np.percentile(x, 90)) if len(x) else None,
                max=float(x.max()) if len(x) else None)


iso = dict(ticks=int(ep.sum()), qp_target_minus_nominal_max_abs=float(np.nanmax(S['iso_err'][ep])),
           levels={int(k): int(v) for k, v in zip(*np.unique(S['level'][ep], return_counts=True))})
summ = dict(mode=mode, version=tq.VERSION[mode], rho=rho,
            active_frac=float(np.mean(S['active'][ep] == 1)), w_gt_005_frac=float(np.mean(S['w'][ep] > 0.05)),
            w=stats(S['w'][act]), vt=stats(S['vt'][act]), a_des=stats(S['a_des'][act]), a_ach=stats(S['a_ach'][act]),
            a_nom=stats(S['a_nom'][act]), resid=stats(S['resid'][act]), resid_nom=stats(S['resid_nom'][act]),
            nominal_below_demand_frac=float(np.mean(S['resid_nom'][act] < 0)) if act.any() else None,
            output_below_demand_frac=float(np.mean(S['resid'][act] < -1e-3)) if act.any() else None,
            s_c=stats(S['s_c'][act]),
            binding_frac=(float(np.mean(S['s_c'][act] > 1e-4)) if mode != 'objective' else None),
            slack_obs_active=stats(S['slack_obs'][act]), slack_obs_episode_max=float(np.nanmax(S['slack_obs'][ep])),
            task_cos=stats(S['task_cos'][act]), base_cos=stats(S['base_cos'][act]),
            base_cos_gt05_frac=float(np.mean(S['base_cos'][act] > 0.5)) if act.any() else None,
            nominal_opposes_t_frac=float(np.mean(S['mt_nom'][act] < 0)) if act.any() else None,
            flips=int(np.nansum(S['flip'][act])),
            src_share={s_: round(float(np.mean(src[act] == s_)), 3) for s_ in sorted(set(src[act]))} if act.any()
            else {})

# ── encounters ─────────────────────────────────────────────────────────────────────────────────────────────────
encs = []
for e in M.get('encounters', []):
    if not e.get('obstructing'):
        continue
    inn = ep & (t >= e['t0']) & (t <= e['t1'])
    a = inn & (S['active'] == 1)
    encs.append(dict(t0=e['t0'], t1=e['t1'], cls=e['cls'], truth_min_gap=e['min_gap'],
                     active_frac=round(float(np.mean(S['active'][inn] == 1)), 2) if inn.any() else None,
                     vt_mean=round(float(np.nanmean(S['vt'][a])), 3) if a.any() else None,
                     a_des_mean=round(float(np.nanmean(S['a_des'][a])), 3) if a.any() else None,
                     a_ach_mean=round(float(np.nanmean(S['a_ach'][a])), 3) if a.any() else None,
                     resid_mean=round(float(np.nanmean(S['resid'][a])), 3) if a.any() else None,
                     s_c_max=round(float(np.nanmax(S['s_c'][a])), 3) if (a.any() and mode != 'objective') else None,
                     task_cos_mean=round(float(np.nanmean(S['task_cos'][a])), 2) if a.any() else None,
                     base_cos_mean=round(float(np.nanmean(S['base_cos'][a])), 2) if a.any() else None,
                     flips=int(np.nansum(S['flip'][a])),
                     src_share={s_: round(float(np.mean(src[a] == s_)), 2) for s_ in sorted(set(src[a]))}
                     if a.any() else {}))

# ── paired fixed-state solves ─────────────────────────────────────────────────────────────────────────────────
P_fam = sp.diags(Pd).tocsc()
P_row, _ = tq.objective_row(P_fam, np.zeros(NV + NS), rho)
T4 = tq.dense_triu_template(Pd, NV)


def solve(P, q, G, h, lb, ub, nsl):
    l, u = build_osqp_bounds(G, h, lb, ub)
    pr = osqp.OSQP(); pr.setup(P=P, q=q, A=build_osqp_A(G, NV, nsl), l=l, u=u, **TOL)
    rs = pr.solve()
    return (None if rs.x is None else rs.x.copy()), int(rs.info.status_val), rs


paired = []
cand = np.flatnonzero(act & (S['level'] == 0) & (S['w'] >= 0.5))
if len(cand) and n_paired > 0:
    groups = []
    for e in encs:
        sel = cand[(t[cand] >= e['t0'] - 3.0) & (t[cand] <= e['t1'])]
        groups.append(list(sel[np.argsort(S['resid_nom'][sel])]))       # most-below-demand nominal first
    rest = [k for k in cand if not any(k in gg for gg in groups)]
    groups.append(list(np.array(rest, int)[np.argsort(S['resid_nom'][rest])]) if rest else [])
    pick = []
    while len(pick) < n_paired and any(groups):
        for gg in groups:
            while gg and any(abs(t[gg[0]] - t[p_]) < 0.3 for p_ in pick):
                gg.pop(0)
            if gg and len(pick) < n_paired:
                pick.append(gg.pop(0))
    for k in sorted(pick):
        r = ticks[k]
        ci = r['circ']
        nc = r['n_c']
        G = r['G'] if nc else None
        h = r['h'] if nc else None
        if G is not None:
            G = np.array(G, float)
        x_off, st_off, rs_off = solve(P_fam, r['qvec'], G, h, r['box_lb'], r['box_ub'], NS)
        if mode == 'objective':
            lam_w = rho * ci['w']
            Pm = T4.copy(); Pm.data = tq.objective_hessian_data(T4, NV, ci['c'], lam_w)
            x_on, st_on, rs_on = solve(Pm, tq.objective_linear(r['qvec'], NV, ci['c'], ci['r'], lam_w), G, h,
                                       r['box_lb'], r['box_ub'], NS)
        else:
            a_, b_ = tq.row_coeffs(ci['c'], ci['r'], ci['w'])
            G2, h2 = tq.augment_row(G, h, NV + NS, NV, a_, b_)
            x_on, st_on, rs_on = solve(P_row, np.append(r['qvec'], 0.0), G2, h2, np.append(r['box_lb'], 0.0),
                                       np.append(r['box_ub'], np.inf), NS + 1)
        c = ci['c']
        e_off = float(c @ x_off[:NV] - ci['r'])
        e_on = float(c @ x_on[:NV] - ci['r'])
        # what the formulation asked for at this state: v3/v5 only the shortfall below the demand, v4 the full gap
        ask = (max(0.0, -e_off) if mode != 'objective' else -e_off)
        # unconstrained (no active row) closed form of the same term: fraction ρw|c|²/(1+ρw|c|²) of the gap
        k_ = rho * ci['w'] * float(c @ c)
        act_off = sorted({GROUP_NAMES[int(gq)] for gq, yv in zip(r['group'], rs_off.y[:nc]) if yv > 1e-6}) if nc else []
        act_on = sorted({GROUP_NAMES[int(gq)] for gq, yv in zip(r['group'], rs_on.y[:nc]) if yv > 1e-6}) if nc else []
        g = r['geom']; Jp = g[1]; n = np.asarray(g[2], float); n /= np.linalg.norm(n)
        d = x_on[:NV] - x_off[:NV]
        paired.append(dict(t=round(float(t[k]), 2), w=round(float(ci['w']), 2), c_norm=round(float(ci['c_norm']), 3),
                           e_nom=round(float(c @ r['pre'] - ci['r']), 3), e_off=round(e_off, 3), e_on=round(e_on, 3),
                           delta_at=round(float(c @ d), 3), ask=round(ask, 3),
                           eff_ratio=(round(float(c @ d) / ask, 3) if abs(ask) > 0.05 else None),
                           free_space_ratio=round(k_ / (1 + k_), 3),
                           mn_delta=round(float(n @ Jp @ d), 3), dq_norm=round(float(np.linalg.norm(d)), 3),
                           s_obs_off=round(float(x_off[NV + G_OBS]), 4), s_obs_on=round(float(x_on[NV + G_OBS]), 4),
                           s_c=(round(float(x_on[-1]), 4) if mode != 'objective' else None),
                           repro_err=round(float(np.max(np.abs(x_on[:NV] - r['qdd_safe']))), 5),
                           status=[st_off, st_on], active_off=act_off, active_on=act_on,
                           already_met_by_hocbf=bool(e_off >= 0.0)))

out = dict(cell=cell, isolation=iso, summary=summ, encounters=encs, paired=paired)
json.dump(out, open(outp + '.json', 'w'), indent=1, default=float)
np.savez_compressed(outp + '.npz', **S, **{'v_' + k: v for k, v in V.items()}, src=src)
print(json.dumps(dict(iso=iso, version=summ['version'], active=summ['active_frac'], binding=summ['binding_frac'],
                      n_enc=len(encs), n_paired=len(paired))))
