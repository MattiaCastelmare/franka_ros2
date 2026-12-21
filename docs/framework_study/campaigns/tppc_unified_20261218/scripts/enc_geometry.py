#!/usr/bin/env python3
"""TPPC ON vs OFF: descriptive geometry of each encounter (plan §4 criterion C, supplements the hc_metrics classes;
it does NOT reclassify). IN THE CONTAINER, read-only, ground truth for evaluation only.

Per encounter window [t0, t1 + 3 s] of the cell's metrics JSON, from the hand control point fr3_link8#2:
  passed      the hand's phase on the circle got past the ball's phase in the task direction (relative phase
              hand − ball crossed 0 forwards) and did not fall back behind it before the window end
  pass_side   where the hand was at that crossing, relative to the task plane x = 0.4 and the circle radius:
              'base side' (x < 0.4 − 5 cm), 'far side' (x > 0.4 + 5 cm), 'in plane, inside the circle' (r < R − 5 cm),
              'in plane, outside the circle', 'on path'
  out_max     max excursion AWAY from the base (x − 0.4) [m];  in_max = max depth toward the base (0.4 − x) [m]
  r_min       min in-plane radius [m] (a chord through the circle has r well below R = 0.25)
  arc_off     forward phase from leaving the path (off > 5 cm) to rejoining it (off < 5 cm) [deg]: the part of the
              circle NOT traversed on the path. arc_block is the part of it within the ball's clearance band
              (ball radius + hand radius + d_safe, at the leave time), arc_skip = arc_off − arc_block.
              If the hand crossed the circle's interior (r_min < R − 10 cm: a chord), its phase is ill-defined near
              the centre, so arc_off is taken FORWARD modulo 360 (the task direction); otherwise it is the unwrapped
              phase change (negative = rejoined behind the leave point). chord = that interior crossing.
usage: enc_geometry.py <cell_dir> <metrics.json>  -> JSON list on stdout
"""
import json, sys
import numpy as np

C = np.array([0.4, 0.0, 0.45]); R = 0.25; DT = 0.01; D_SAFE = 0.10
rd, mp = sys.argv[1].rstrip('/'), sys.argv[2]
ep = json.load(open(rd + '/run_manifest_sim.json'))['episode']
M = json.load(open(mp))
t_start, t_end = ep['t_start_sim'], ep['t_end_sim']
g = np.arange(t_start + 0.2, t_end - 0.05, DT); tg = g - t_start
z = np.load(rd + '/truth.npz', allow_pickle=True)
ii = np.clip(np.searchsorted(z['t'], g), 0, len(z['t']) - 1)
lab = list(z['labels'])
H = z['cp'][ii][:, lab.index('fr3_link8#2')]; r_hand = float(z['cp_radius'][lab.index('fr3_link8#2')])
P = z['p'][ii]; rb = z['obstacle_radius']
ryz = np.hypot(H[:, 1] - C[1], H[:, 2] - C[2]); off = np.hypot(H[:, 0] - C[0], ryz - R)
th = np.unwrap(np.arctan2(H[:, 2] - C[2], H[:, 1] - C[1]))          # task direction = increasing phase (verified)
out = []
for e in M.get('encounters', []):
    if not e.get('obstructing', True):
        continue
    b = int(e.get('obstacle', 0))
    a = int(np.searchsorted(tg, e['t0'])); f = min(len(tg) - 1, int(np.searchsorted(tg, e['t1'] + 3.0)))
    sl = slice(a, f + 1)
    Pb = P[sl, b]; phb = np.arctan2(Pb[:, 2] - C[2], Pb[:, 1] - C[1])
    rel = np.unwrap(np.arctan2(np.sin(th[sl] - phb), np.cos(th[sl] - phb)))   # hand − ball, continuous
    cross = np.flatnonzero((rel[:-1] < 0) & (rel[1:] >= 0))
    passed = bool(len(cross)) and bool(rel[-1] > 0)
    side = None
    if passed:
        k = a + cross[-1] + 1
        dx = H[k, 0] - C[0]
        side = ('base side' if dx < -0.05 else 'far side' if dx > 0.05 else
                'on path' if off[k] < 0.05 else
                'in plane, inside the circle' if ryz[k] < R - 0.05 else 'in plane, outside the circle')
    # arc not traversed on the path: first leave inside the window, the next rejoin
    lv = np.flatnonzero(off[sl] >= 0.05)
    arc_off = arc_block = None; chord_ = None
    if len(lv):
        i0 = a + lv[0]
        rj = np.flatnonzero(off[i0:] < 0.05)
        if len(rj):
            i1 = i0 + rj[0]
            chord_ = bool(ryz[i0:i1 + 1].min() < R - 0.10)
            arc_off = float(np.degrees(th[i1] - th[i0]))
            if chord_:
                arc_off = arc_off % 360.0
            phis = th[i0] + np.radians(np.arange(0.0, max(arc_off, 0.0) + 1e-9, 1.0))
            pts = np.stack([np.full_like(phis, C[0]), C[1] + R * np.cos(phis), C[2] + R * np.sin(phis)], -1)
            blk = np.linalg.norm(pts - P[i0, b], axis=1) < rb[b] + r_hand + D_SAFE
            arc_block = float(blk.sum())                                     # 1-degree samples
    out.append(dict(t0=e['t0'], t1=e['t1'], cls=e['cls'], passed=passed, pass_side=side,
                    out_max=round(float(np.max(H[sl, 0] - C[0])), 3), in_max=round(float(np.max(C[0] - H[sl, 0])), 3),
                    r_min=round(float(ryz[sl].min()), 3),
                    chord=chord_, arc_off=None if arc_off is None else round(arc_off),
                    arc_block=None if arc_block is None else round(arc_block),
                    arc_skip=None if arc_off is None else round(arc_off - arc_block)))
print(json.dumps(out))
