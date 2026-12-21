#!/usr/bin/env python3
"""Link Speed Cap ablation: link-speed series of one cell, for the video strip and the report (IN THE CONTAINER,
read-only; ground truth only for evaluation/display).

  t_cd, vl_speed, vl_cap   CBFDIAG `vlink=<speed>/<cap>` (sim time): the tightest link-speed row's point speed and
                           its allowance; 0/0 on a tick without link-speed rows (always 0/0 with the cap off)
  d_min, d_sc              CBFDIAG: the filter's own obstacle gap (perceived) and self-collision gap
  v_ref                    the cap's formula evaluated on the filter's own inputs, whether or not it is enforced:
                           min(link_speed_max, d_min / (d_safe / v_at_d_safe), d_sc / link_speed_reaction_s)
                           = min(1.3, d_min / 0.10, d_sc / 0.20) with the REF parameters (read from the dump or yaml)
  t, v_cp_max, v_hand      truth: the fastest control point's speed and the hand control point's speed (100 Hz,
                           central difference over ±0.05 s of the truth grid)
usage: vlink_series.py <cell_dir> <out.npz>   -> one JSON summary line
"""
import json, re, sys
import numpy as np

rd, out = sys.argv[1].rstrip('/'), sys.argv[2]
NUM = r'([-+]?(?:[\d.]+(?:e[-+]?\d+)?|inf|nan))'
ep = json.load(open(rd + '/run_manifest_sim.json'))['episode']
t0, t1 = ep['t_start_sim'], ep['t_end_sim']
V_MAX, T_OBS, T_SC = 1.3, 0.10 / 1.0, 0.20                      # REF: link_speed_max, d_safe/v_at_d_safe, reaction_s
R = []
for ln in open(rd + '/launch.log', errors='replace'):
    if 'CBFDIAG t=' not in ln:
        continue
    m = re.search(r'CBFDIAG t=' + NUM, ln); v = re.search(r' vlink=' + NUM + '/' + NUM, ln)
    a = re.search(r' d_min=' + NUM, ln); b = re.search(r' d_sc=' + NUM, ln)
    if not (m and v and a and b):
        continue
    t = float(m.group(1))
    if t0 <= t <= t1:
        R.append((t - t0, float(v.group(1)), float(v.group(2)), float(a.group(1)), float(b.group(1))))
R = np.array(R)
v_ref = np.minimum(V_MAX, np.minimum(np.maximum(R[:, 3], 0) / T_OBS, np.maximum(R[:, 4], 0) / T_SC))
z = np.load(rd + '/truth.npz', allow_pickle=True)
tt = z['t']; lab = list(z['labels'])
g = np.arange(t0 + 0.2, t1 - 0.05, 0.01)
k = np.clip(np.searchsorted(tt, g), 1, len(tt) - 2)
km = np.clip(np.searchsorted(tt, g - 0.05), 0, len(tt) - 1); kp = np.clip(np.searchsorted(tt, g + 0.05), 0, len(tt) - 1)
CP = z['cp']                                                   # (N, ncp, 3)
V = np.linalg.norm(CP[kp] - CP[km], axis=2) / np.maximum(tt[kp] - tt[km], 1e-6)[:, None]
v_cp = V.max(1); v_hand = V[:, lab.index('fr3_link8#2')]
bad = (tt[kp] - tt[km]) < 0.05                              # truth-grid gap: no valid difference
v_cp[bad] = np.nan; v_hand[bad] = np.nan
rows = R[:, 2] > 0
np.savez(out, t_cd=R[:, 0], vl_speed=R[:, 1], vl_cap=R[:, 2], d_min=R[:, 3], d_sc=R[:, 4], v_ref=v_ref,
         t=g - t0, v_cp_max=v_cp, v_hand=v_hand)
print(json.dumps(dict(cbfdiag_lines=int(len(R)), with_rows=int(rows.sum()),
                      cap_eq_sc_term=(float(np.mean(np.abs(R[rows, 2] - np.minimum(V_MAX, R[rows, 4] / T_SC)) < 0.01))
                                      if rows.any() else None),
                      speed_over_cap_max=(float(np.max(R[rows, 1] / R[rows, 2])) if rows.any() else None),
                      v_ref_median=float(np.median(v_ref)), v_ref_min=float(v_ref.min()),
                      v_cp_max_p99=float(np.nanpercentile(v_cp, 99)), v_cp_max_max=float(np.nanmax(v_cp)),
                      v_hand_max=float(np.nanmax(v_hand)),
                      frac_time_vcp_over_vref=float(np.nanmean(np.where(np.isfinite(v_cp), v_cp > np.interp(g - t0, R[:, 0], v_ref), np.nan))))))
