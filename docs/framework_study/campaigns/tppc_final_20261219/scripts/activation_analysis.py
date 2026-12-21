#!/usr/bin/env python3
"""TPPC final campaign, plan §7.2: when the circulation engages, per obstructing encounter. IN THE CONTAINER.

Inputs: a cell's tppc_study.pkl (w per QP tick; the activation signals h_pred / h_now are logged in tdiag by this
campaign's cells and are recomputed with tppc.predict_conflict for older cells), its hc_metrics json (encounters,
truth minimum per encounter) and its passage json (side-neutral class).
Per obstructing encounter:
  t_on       start of the continuous w ≥ 0.5 run holding at (or last before) the truth minimum, ≤ 10 s back
  lead_s     t_min - t_on                                 (how far ahead of the closest approach it engaged)
  w_at_t0    w when the encounter window opens; w_at_min at the truth minimum
  tail_s     time after the encounter window closes until w < 0.05 (or the episode ends: censored)
  stopped_s  the encounter's stopped time (hc_metrics)
Episode: fraction of ticks with w > 0.05, with w ≥ 0.5, and the fraction of the engaged time in which the
perceived gap is ≥ 2 h_e (no current threat: engagement carried by the prediction or by the rate limit only).
usage: activation_analysis.py <cell_dir> <metrics.json> <passage.json> <out.json> [--h_e 0.10]
"""
import json, pickle, sys
import numpy as np
from franka_experiments.utils import tppc as v0
from franka_experiments.utils import tppc_qp as tq

D_SAFE = 0.10
cell, mpath, ppath, outp = sys.argv[1].rstrip('/'), sys.argv[2], sys.argv[3], sys.argv[4]
h_e = float(sys.argv[sys.argv.index('--h_e') + 1]) if '--h_e' in sys.argv else 0.10
T0 = json.load(open(cell + '/run_manifest_sim.json'))['episode']['t_start_sim']
M = json.load(open(mpath))
P = json.load(open(ppath))
T, W, HN, HP = [], [], [], []
with open(cell + '/tppc_study.pkl', 'rb') as fh:
    while True:
        try:
            r = pickle.load(fh)
        except (EOFError, pickle.UnpicklingError):
            break
        if r.get('kind') == 'header':
            continue
        t = r['t'] - T0
        if not (0.0 <= t <= 30.5):
            continue
        td = r.get('tdiag') or {}
        g = r.get('geom')
        hn = hp = np.nan
        if g is not None and np.isfinite(g[0]):
            hn = td.get('h_now', tq.current_gap(g) - D_SAFE)
            hp = td.get('h_pred', np.nan)
            if not np.isfinite(hp) and r.get('prev') is not None:
                _, _, n, _, p, o, v_o, off = g
                nn = np.asarray(n, float) / max(np.linalg.norm(n), 1e-12)
                hp = v0.predict_conflict(r['prev'], np.asarray(p, float), np.asarray(o, float), nn,
                                         np.zeros(3) if v_o is None else np.asarray(v_o, float), 0.05, off, D_SAFE,
                                         h_e)[0]
        T.append(t); W.append(float(td.get('w', 0.0))); HN.append(float(hn)); HP.append(float(hp))
T, W, HN, HP = map(np.asarray, (T, W, HN, HP))

# the truth minimum per encounter from the metrics' encounter list; the passage classes by time overlap
encs = []
pcls = P if isinstance(P, list) else P.get('encounters', [])
z = np.load(cell + '/truth.npz', allow_pickle=True)
_tt = z['t'] - T0; _g = z['gap']; _G = _g.reshape(len(_tt), -1).min(1)          # whole-arm truth min gap

for e in M.get('encounters', []):
    if not e.get('obstructing'):
        continue
    t0, t1 = e['t0'], e['t1']
    inn = (T >= t0) & (T <= t1)
    zi = (_tt >= t0) & (_tt <= t1)
    t_min = float(_tt[zi][np.argmin(_G[zi])]) if zi.any() else (t0 + t1) / 2      # truth minimum of the encounter
    # start of the continuous w ≥ 0.5 run that holds at (or last before) the truth minimum; search back ≤ 10 s
    k = int(np.searchsorted(T, t_min))
    k = min(k, len(T) - 1)
    while k > 0 and W[k] < 0.5 and T[k] > t_min - 10.0:
        k -= 1
    t_on = None
    if W[k] >= 0.5:
        while k > 0 and W[k - 1] >= 0.5 and T[k - 1] > t_min - 10.0:
            k -= 1
        t_on = float(T[k])
    after = (T > t1)
    off = after & (W < 0.05)
    tail = (float(T[off][0]) - t1) if off.any() else (float(T[-1]) - t1 if after.any() else 0.0)
    pc = next((p for p in pcls if p.get('t0', -1) <= t_min <= p.get('t1', -1)), None)
    encs.append(dict(t0=round(t0, 2), t1=round(t1, 2), t_min=round(t_min, 2), truth_min_gap=e['min_gap'],
                     cls_metrics=e['cls'], cls_passage=(pc or {}).get('cls'),
                     t_on=None if t_on is None else round(t_on, 2),
                     lead_s=None if t_on is None else round(t_min - t_on, 2),
                     w_at_t0=round(float(np.interp(t0, T, W)), 2), w_at_min=round(float(np.interp(t_min, T, W)), 2),
                     w_mean=round(float(W[inn].mean()), 2) if inn.any() else None,
                     tail_s=round(tail, 2), tail_censored=not off.any(),
                     stopped_s=e.get('stopped_s')))
eng = W > 0.05
out = dict(cell=cell.split('/')[-1],
           episode=dict(w_gt_005_frac=round(float(eng.mean()), 3), w_ge_05_frac=round(float(np.mean(W >= 0.5)), 3),
                        engaged_with_gap_ge_2he_frac=round(float(np.mean(HN[eng] >= 2 * h_e)), 3) if eng.any() else None,
                        engaged_with_hnow_gt_he_frac=round(float(np.mean(HN[eng] > h_e)), 3) if eng.any() else None,
                        h_pred_lt_hnow_frac=round(float(np.nanmean(HP[eng] < HN[eng] - 1e-3)), 3) if eng.any() else None),
           encounters=encs)
json.dump(out, open(outp, 'w'), indent=1)
np.savez_compressed(outp.replace('.json', '.npz'), t=T, w=W, h_now=HN, h_pred=HP)
print(json.dumps(out['episode']), len(encs))
