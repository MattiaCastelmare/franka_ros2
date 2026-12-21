#!/usr/bin/env python3
"""TPPC ON vs OFF campaign: offline analysis of one cell's tppc_study.pkl (plan §2 isolation, §5 decomposition,
§6 constraint influence and paired solves, §7 prediction). Runs IN THE CONTAINER (osqp, franka_experiments).

usage: tppc_analysis.py <cell_dir> <metrics.json> <out_prefix> [--paired N]
Writes <out_prefix>.json (summary) and <out_prefix>.npz (per-tick series for the plots).
"""
import json, pickle, sys

import numpy as np
import osqp
import scipy.sparse as sp

from franka_experiments.utils import tppc as tppc_mod
from franka_experiments.utils.cbf_state_rows import GROUP_NAMES

NV, NS = 7, 7
W_MIN, MT_MIN = 0.5, 0.2          # plan §5 validity conditions
BASE = np.array([-1.0, 0.0, 0.0])  # toward the robot base = −x (the task circle lies in a y–z plane at x = C_x)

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
        if r.get('kind') == 'header':
            hdr = r
        else:
            ticks.append(r)
assert hdr is not None and ticks, 'empty log'
Pd = hdr['P_diag']
T_ON = hdr['tppc_enabled']

# ── per-tick series ─────────────────────────────────────────────────────────────────────────────────────────────
keys = ['t', 'w', 'hhat', 'vt', 'mt_nom', 'mt_b', 'mt_ref', 'mt_dq', 'mt_safe', 'mn_nom', 'mn_b', 'mn_ref', 'mn_dq',
        'mn_safe', 'ct_jd', 'cn_jd', 'iso_err', 'kkt_res', 'hbar', 'task_cos', 'base_cos', 'flip', 'has_geom', 'level',
        'b_norm'] + [f'mt_f_{g}' for g in GROUP_NAMES] + ['mt_f_state', 'mt_f_slew'] + \
       [f'mn_f_{g}' for g in GROUP_NAMES] + ['mn_f_state', 'mn_f_slew'] + [f'y_{g}' for g in GROUP_NAMES]
S = {k: np.full(len(ticks), np.nan) for k in keys}
V = {k: np.full((len(ticks), 3), np.nan) for k in ('p_cp', 'n', 't_hat', 'o', 'd_task')}   # for the video arrows
src = []
prev_t = None
for i, r in enumerate(ticks):
    t = r['t'] - t0
    pre, b = r['pre'], (np.zeros(NV) if r['bias'] is None else r['bias'])
    ref = -r['qvec'][:NV]
    safe = r['qdd_safe']
    dq = safe - ref
    S['t'][i] = t
    S['level'][i] = r['level']
    S['b_norm'][i] = float(np.linalg.norm(b))
    # isolation (plan §2 b, c): the QP target is exactly pre (B) or pre + b (T)
    S['iso_err'][i] = float(np.max(np.abs(ref - (pre + b if T_ON else pre))))
    S['w'][i] = r['tdiag'].get('w', 0.0) if r['tdiag'] else 0.0
    S['hhat'][i] = r['tdiag'].get('h_hat', np.inf) if r['tdiag'] else np.inf
    S['vt'][i] = r['tdiag'].get('vt', np.nan) if r['tdiag'] else np.nan
    src.append(r['tdiag'].get('src', '-') if r['tdiag'] else '-')
    # exact attribution of the QP correction (plan §6a): (q̈ − ref) = −(Σ y_i a_i + y_box) / P_qq
    contrib = {}
    if r['y'] is not None and r['x'] is not None and r['level'] == 0:
        y = r['y']; ybox = y[-(NV + NS):][:NV]
        nc = r['n_c']
        parts = {g: np.zeros(NV) for g in GROUP_NAMES}
        if nc:
            G, grp, yG = r['G'], r['group'], y[:nc]
            for gi, gname in enumerate(GROUP_NAMES):
                sel = grp == gi
                if sel.any():
                    parts[gname] = -(G[sel, :NV].T @ yG[sel]) / Pd[:NV]
                    S[f'y_{gname}'][i] = float(np.sum(np.abs(yG[sel] * np.linalg.norm(G[sel, :NV], axis=1))))
        slew = np.zeros(NV); state = np.zeros(NV)
        for j in range(NV):
            v = -ybox[j] / Pd[j]
            if ybox[j] > 0:          # upper bound active
                tight = r['box_ub'][j] < r['state_ub'][j] - 1e-9
            elif ybox[j] < 0:
                tight = r['box_lb'][j] > r['state_lb'][j] + 1e-9
            else:
                continue
            (slew if tight else state)[j] = v
        parts['state'], parts['slew'] = state, slew
        tot = sum(parts.values())
        S['kkt_res'][i] = float(np.linalg.norm((r['x'][:NV] - ref) - tot))
        contrib = parts
    g = r['geom']
    if g is not None and r['t_hat'] is not None and np.isfinite(g[0]):
        h_bar, Jp, n, lbl, p, o, v_o, off = g
        n = np.asarray(n, float); n /= max(np.linalg.norm(n), 1e-12)
        th = r['t_hat']
        S['has_geom'][i] = 1.0
        V['p_cp'][i], V['n'][i], V['t_hat'][i], V['o'][i] = p, n, th, o
        S['hbar'][i] = h_bar
        for nm, X in (('nom', pre), ('b', b), ('ref', ref), ('dq', dq), ('safe', safe)):
            S[f'mt_{nm}'][i] = float(th @ Jp @ X)
            S[f'mn_{nm}'][i] = float(n @ Jp @ X)
        if r['jd'] is not None:
            S['ct_jd'][i] = float(th @ r['jd']); S['cn_jd'][i] = float(n @ r['jd'])
        for k, v in contrib.items():
            S[f'mt_f_{k}'][i] = float(th @ Jp @ v); S[f'mn_f_{k}'][i] = float(n @ Jp @ v)
        if r['prev'] is not None and len(r['prev']['P']) > 1:
            d = r['prev']['P'][1] - r['prev']['P'][0]
            if np.linalg.norm(d) > 1e-9:
                S['task_cos'][i] = float(th @ d / np.linalg.norm(d))
                if 'd_task' in V:
                    V['d_task'][i] = d / np.linalg.norm(d)
        S['base_cos'][i] = float(th @ BASE)
        if prev_t is not None:
            S['flip'][i] = float(th @ prev_t < 0.0)
        prev_t = th
    else:
        prev_t = None

t = S['t']
ep = (t >= 0) & (t <= 30.5)
src = np.array(src)

# ── isolation summary ───────────────────────────────────────────────────────────────────────────────────────────
iso = dict(ticks=int(ep.sum()), qp_target_max_abs_err=float(np.nanmax(S['iso_err'][ep])),
           applied_bias_max=(float(np.nanmax(S['b_norm'][ep])) if T_ON else 0.0),
           shadow_bias_max=(None if T_ON else float(np.nanmax(S['b_norm'][ep]))),
           kkt_res_p99=float(np.nanpercentile(S['kkt_res'][ep], 99)), kkt_res_max=float(np.nanmax(S['kkt_res'][ep])),
           P_qq=[float(x) for x in Pd[:NV]], levels={int(k): int(v) for k, v in
                                                       zip(*np.unique(S['level'][ep], return_counts=True))})

# ── decomposition summary (plan §5) ─────────────────────────────────────────────────────────────────────────────
valid = ep & (S['w'] >= W_MIN) & (np.abs(S['mt_b']) >= MT_MIN) & (S['level'] == 0)
c = -S['mt_dq'][valid] / S['mt_b'][valid]
cls = dict(survives=int((c <= 0.25).sum()), attenuated=int(((c > 0.25) & (c < 0.75)).sum()),
           cancelled=int(((c >= 0.75) & (c <= 1.25)).sum()), reversed=int((c > 1.25).sum()))
def stats(x):
    x = x[np.isfinite(x)]
    return dict(n=int(len(x)), mean=float(x.mean()) if len(x) else None, median=float(np.median(x)) if len(x) else None,
                p10=float(np.percentile(x, 10)) if len(x) else None, p90=float(np.percentile(x, 90)) if len(x) else None)
dec = dict(valid_ticks=int(valid.sum()), w_ge_05_ticks=int((ep & (S['w'] >= W_MIN)).sum()),
           c_ratio=stats(c), classes=cls,
           mean_on_valid={k: float(np.nanmean(S[k][valid])) if valid.any() else None
                          for k in ('mt_nom', 'mt_b', 'mt_ref', 'mt_dq', 'mt_safe', 'mn_nom', 'mn_b', 'mn_ref', 'mn_dq',
                                    'mn_safe', 'ct_jd', 'cn_jd')},
           family_mt_on_valid={k: float(np.nanmean(S[f'mt_f_{k}'][valid])) if valid.any() else None
                               for k in list(GROUP_NAMES) + ['state', 'slew']},
           family_mn_on_valid={k: float(np.nanmean(S[f'mn_f_{k}'][valid])) if valid.any() else None
                               for k in list(GROUP_NAMES) + ['state', 'slew']})
# opposing share among the valid ticks: the family whose tangential part is most negative relative to b
opp = {}
if valid.any():
    sgn = np.sign(S['mt_b'][valid])
    for k in list(GROUP_NAMES) + ['state', 'slew']:
        v = S[f'mt_f_{k}'][valid] * sgn
        opp[k] = dict(mean_signed=float(np.nanmean(v)), share_opposing=float(np.nanmean(v < -0.05)))
dec['family_vs_bias_sign'] = opp

# ── encounters and prediction (plan §7) ─────────────────────────────────────────────────────────────────────────
ser = None
encs = []
for e in M.get('encounters', []):
    if not e.get('obstructing'):
        continue
    a, z = e['t0'], e['t1']
    win = ep & (t >= a - 3.0) & (t <= z)
    inn = ep & (t >= a) & (t <= z)
    hb = np.where(inn & np.isfinite(S['hbar']), S['hbar'], np.inf)
    k_min = int(np.argmin(hb)) if np.isfinite(hb).any() else None
    act = None
    if win.any():
        idx = np.flatnonzero(win)
        on = S['w'][idx] > 0.05
        if on.any():
            # the last rising edge at or before the closest perceived approach (or the window end)
            kend = k_min if k_min is not None else idx[-1]
            ok = idx[(idx <= kend) & on]
            if len(ok):
                j = ok[-1]
                while j - 1 >= idx[0] and S['w'][j - 1] > 0.05:
                    j -= 1
                act = j
    pred = {}
    if act is not None:
        r = ticks[act]
        g = r['geom']
        if g is not None and r['prev'] is not None:
            h_bar, Jp, n, lbl, p, o, v_o, off = g
            n = np.asarray(n, float); n /= max(np.linalg.norm(n), 1e-12)
            hh, kstar, _ = tppc_mod.predict_conflict(r['prev'], np.asarray(p, float), np.asarray(o, float), n,
                                                     np.zeros(3) if v_o is None else np.asarray(v_o, float),
                                                     0.05, off, hdr['d_safe'], hdr['tppc_engage_margin'])
            pred = dict(t_act=round(float(t[act]), 2), pred_conflict_tau_s=round(float(r['prev']['tau'][kstar]), 3),
                        pred_min_clearance=round(float(hh + hdr['d_safe']), 3), cp=lbl,
                        perceived_clearance_at_act=round(float(h_bar + hdr['d_safe']), 3))
    sl = inn & (S['has_geom'] == 1)
    encs.append(dict(t0=a, t1=z, cls=e['cls'], truth_min_gap=e['min_gap'], max_depth=e['max_depth'],
                     enc_prog=e['enc_prog'], tan_share=e['tan_share'], rejoin_s=e['rejoin_s'],
                     reversal_deg=e['reversal_deg'], skipped_deg=e['skipped_deg'],
                     perceived_min_clearance=(round(float(hb[k_min] + hdr['d_safe']), 3) if k_min is not None else None),
                     t_perceived_min=(round(float(t[k_min]), 2) if k_min is not None else None),
                     w_at_perceived_min=(round(float(S['w'][k_min]), 2) if k_min is not None else None),
                     lead_s=(round(float(t[k_min] - t[act]), 2) if (k_min is not None and act is not None) else None),
                     w_mean=round(float(np.nanmean(S['w'][inn])), 2) if inn.any() else None,
                     flips=int(np.nansum(S['flip'][sl])),
                     src_share={s_: round(float(np.mean(src[sl] == s_)), 2) for s_ in ('goal', 'obstacle', 'fast')}
                     if sl.any() else {},
                     task_cos_mean=round(float(np.nanmean(S['task_cos'][sl & (S['w'] > 0.05)])), 2)
                     if (sl & (S['w'] > 0.05)).any() else None,
                     base_cos_mean=round(float(np.nanmean(S['base_cos'][sl & (S['w'] > 0.05)])), 2)
                     if (sl & (S['w'] > 0.05)).any() else None,
                     vt_mean=round(float(np.nanmean(S['vt'][sl & (S['w'] > 0.05)])), 3)
                     if (sl & (S['w'] > 0.05)).any() else None,
                     mt_b_mean=round(float(np.nanmean(S['mt_b'][sl & (S['w'] > 0.05)])), 3)
                     if (sl & (S['w'] > 0.05)).any() else None,
                     mt_safe_minus_nom_mean=round(float(np.nanmean((S['mt_safe'] - S['mt_nom'])[sl & (S['w'] > 0.05)])), 3)
                     if (sl & (S['w'] > 0.05)).any() else None, **pred))

# ── paired offline solves (plan §6b), T only ───────────────────────────────────────────────────────────────────
paired = []
if T_ON and n_paired > 0:
    cand = np.flatnonzero(valid)
    # spread over encounters: per encounter the largest |m_t(b)| first, round-robin
    groups = []
    for e in encs:
        sel = cand[(t[cand] >= e['t0'] - 3.0) & (t[cand] <= e['t1'])]
        groups.append(list(sel[np.argsort(-np.abs(S['mt_b'][sel]))]))
    rest = [k for k in cand if not any(k in gg for gg in groups)]
    groups.append(list(np.array(rest, int)[np.argsort(-np.abs(S['mt_b'][rest]))]) if rest else [])
    pick = []
    while len(pick) < n_paired and any(groups):
        for gg in groups:
            # at least 0.3 s apart from an already picked tick
            while gg and any(abs(t[gg[0]] - t[p_]) < 0.3 for p_ in pick):
                gg.pop(0)
            if gg and len(pick) < n_paired:
                pick.append(gg.pop(0))
    for k in sorted(pick):
        r = ticks[k]
        nc = r['n_c']
        G = r['G'] if nc else np.zeros((0, NV + NS))
        A = sp.csc_matrix(np.vstack([G, np.eye(NV + NS)]))
        lo = np.concatenate([np.full(nc, -np.inf), r['box_lb']])
        hi = np.concatenate([r['h'] if nc else np.zeros(0), r['box_ub']])
        P = sp.diags(Pd).tocsc()
        out = {}
        for tag, refv in (('on', -r['qvec'][:NV]), ('off', r['pre'])):
            q = r['qvec'].copy(); q[:NV] = -refv
            for mode, kw in (('node', dict(max_iter=hdr['osqp_max_iter'])),
                             ('tight', dict(eps_abs=1e-9, eps_rel=1e-9, max_iter=200000, polish=True))):
                pr = osqp.OSQP(); pr.setup(P=P, q=q, A=A, l=lo, u=hi, verbose=False, **kw)
                rs = pr.solve()
                out[f'{tag}_{mode}'] = (rs.x[:NV].copy() if rs.x is not None else None, int(rs.info.status_val))
                if mode == 'tight' and nc and rs.y is not None:     # active G families of this solve (y > 0)
                    out[f'{tag}_act'] = sorted({GROUP_NAMES[int(gq)] for gq, yv in zip(r['group'], rs.y[:nc])
                                                if yv > 1e-6})
        g = r['geom']; h_bar, Jp, n, lbl, p, o, v_o, off = g
        n = np.asarray(n, float); n /= np.linalg.norm(n)
        th = r['t_hat']
        d_eff = out['on_tight'][0] - out['off_tight'][0]
        b = r['bias']
        paired.append(dict(t=round(float(t[k]), 2), cp=lbl, w=round(float(S['w'][k]), 2),
                           mt_b=round(float(th @ Jp @ b), 3), mt_eff=round(float(th @ Jp @ d_eff), 3),
                           mn_b=round(float(n @ Jp @ b), 3), mn_eff=round(float(n @ Jp @ d_eff), 3),
                           eff_ratio_t=round(float((th @ Jp @ d_eff) / (th @ Jp @ b)), 3),
                           dq_eff_norm=round(float(np.linalg.norm(d_eff)), 3), b_norm=round(float(np.linalg.norm(b)), 3),
                           repro_err=round(float(np.max(np.abs(out['on_node'][0] - r['qdd_safe']))), 6),
                           tight_vs_node_on=round(float(np.max(np.abs(out['on_tight'][0] - out['on_node'][0]))), 6),
                           status=[out[x][1] for x in ('on_node', 'off_node', 'on_tight', 'off_tight')],
                           active_on_tight=out.get('on_act', []), active_off_tight=out.get('off_act', []),
                           mt_off_minus_ref=round(float(th @ Jp @ (out['off_tight'][0] - r['pre'])), 3),
                           mt_on_minus_ref=round(float(th @ Jp @ (out['on_tight'][0] - r['pre'] - b)), 3),
                           active_families=sorted({GROUP_NAMES[int(gq)] for gq, yv in
                                                   zip(r['group'], r['y'][:nc]) if yv > 1e-6}) if nc else []))

json.dump(dict(cell=cell, tppc_enabled=bool(T_ON), shadow=bool(hdr['shadow']), isolation=iso, decomposition=dec,
               encounters=encs, paired=paired,
               src_share_w={s_: round(float(np.mean(src[ep & (S['w'] > 0.05)] == s_)), 3)
                            for s_ in ('goal', 'obstacle', 'fast')} if (ep & (S['w'] > 0.05)).any() else {},
               w_active_frac=round(float(np.mean(S['w'][ep] > 0.05)), 3),
               flips_total=int(np.nansum(S['flip'][ep & (S['w'] > 0.05)]))),
          open(outp + '.json', 'w'), indent=1, default=float)
np.savez_compressed(outp + '.npz', **{k: v for k, v in S.items()}, **{'v_' + k: v for k, v in V.items()}, src=src)
print(json.dumps(dict(iso=iso, valid=dec['valid_ticks'], classes=cls, n_enc=len(encs), n_paired=len(paired))))
