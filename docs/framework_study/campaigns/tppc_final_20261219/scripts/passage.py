#!/usr/bin/env python3
"""TPPC final campaign (2026-12-19): SIDE-NEUTRAL passage classes of each obstructing encounter (CAMPAIGN_PLAN.md §5,
fixed before results). IN THE CONTAINER, read-only; ground truth for EVALUATION only.

Replaces the earlier criteria that counted a toward-base excursion as retreat. Which side the hand passes on is
recorded (descriptive), never scored. Built on enc_geometry.py of the unified campaign (same 'passed' rule, same
arc bookkeeping), made box-aware: distances to the obstacle use the exact point-to-box distance when truth.npz carries
obstacle_half_extents (else |p - c| - r).

Per obstructing encounter of the cell's metrics JSON (hc_metrics.py), window [t0, t1 + 3 s]:
  passed     the hand's phase got past the obstacle centre's phase in the task direction and stayed past
  side       base side (x < 0.4 - 5 cm) / far side (x > 0.4 + 5 cm) / in plane inside / outside the circle / on path
  D_req      obstacle half-thickness (sphere r; box: smallest half side) + hand radius + d_safe
  off_max    largest distance of the hand from the circle in the window
  arc_skip   forward arc left off-path that was not inside the obstacle's clearance band (hand radius + d_safe from
             its surface, at the leave time)
  rejoin_s   from t1 until the hand is back within 5 cm of the circle (None = not within the episode)
  min_gap    truth minimum gap of the whole arm to this obstacle in [t0, t1]
  left       (moving obstacles) the obstacle moved more than 5 cm during the encounter AND at t1 its surface is at least
             hand radius + d_safe from the whole task circle (plan §11, change 1: the first rule, "no longer within its
             band of the hand's arc +-45 deg", counted a STATIC ball as having left when the hand turned back)
Classes, first match:
  unsafe                    min_gap < d_safe
  passage                   passed and off_max <= D_req + 0.10 and arc_skip <= 45 and rejoin_s <= 3
  passage_large_deviation   passed otherwise
  yield                     not passed, left, off_max <= D_req + 0.10 and rejoin_s <= 3
  blocked                   not passed otherwise
usage: passage.py <cell_dir> <metrics.json>  -> JSON list on stdout
"""
import json, sys
import numpy as np

C = np.array([0.4, 0.0, 0.45]); R = 0.25; DT = 0.01; D_SAFE = 0.10
DEV_ALLOW = 0.10; ARC_ALLOW = 45.0; REJOIN_ALLOW = 3.0
rd, mp = sys.argv[1].rstrip('/'), sys.argv[2]
ep = json.load(open(rd + '/run_manifest_sim.json'))['episode']
M = json.load(open(mp))
t_start, t_end = ep['t_start_sim'], ep['t_end_sim']
g = np.arange(t_start + 0.2, t_end - 0.05, DT); tg = g - t_start
z = np.load(rd + '/truth.npz', allow_pickle=True)
ii = np.clip(np.searchsorted(z['t'], g), 0, len(z['t']) - 1)
lab = list(z['labels'])
H = z['cp'][ii][:, lab.index('fr3_link8#2')]; r_hand = float(z['cp_radius'][lab.index('fr3_link8#2')])
P = z['p'][ii]; rb = np.asarray(z['obstacle_radius'], float)
HE = np.asarray(z['obstacle_half_extents'] if 'obstacle_half_extents' in z.files else np.zeros((len(rb), 3)),
                float).reshape(len(rb), 3)
gap = z['gap'][ii].reshape(len(g), len(lab), -1)


def surf(pts, cb, b):
    if np.any(HE[b] > 0):
        q = np.abs(pts - cb) - HE[b]
        return np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(q.max(axis=-1), 0.0) - rb[b]
    return np.linalg.norm(pts - cb, axis=-1) - rb[b]


def circle(phi):
    return np.stack([np.full_like(phi, C[0]), C[1] + R * np.cos(phi), C[2] + R * np.sin(phi)], -1)


ryz = np.hypot(H[:, 1] - C[1], H[:, 2] - C[2]); off = np.hypot(H[:, 0] - C[0], ryz - R)
th = np.unwrap(np.arctan2(H[:, 2] - C[2], H[:, 1] - C[1]))          # task direction = increasing phase (verified)
hphi = np.arctan2(H[:, 2] - C[2], H[:, 1] - C[1])
out = []
for e in M.get('encounters', []):
    if not e.get('obstructing', True):
        continue
    b = int(e.get('obstacle', 0))
    half = float(rb[b]) if not np.any(HE[b] > 0) else float(HE[b].min())
    d_req = half + r_hand + D_SAFE
    a = int(np.searchsorted(tg, e['t0'])); e1 = min(len(tg) - 1, int(np.searchsorted(tg, e['t1'])))
    f = min(len(tg) - 1, int(np.searchsorted(tg, e['t1'] + 3.0)))
    sl = slice(a, f + 1)
    Pb = P[sl, b]; phb = np.arctan2(Pb[:, 2] - C[2], Pb[:, 1] - C[1])
    rel = np.unwrap(np.arctan2(np.sin(th[sl] - phb), np.cos(th[sl] - phb)))   # hand − obstacle, continuous
    cross = np.flatnonzero((rel[:-1] < 0) & (rel[1:] >= 0))
    passed = bool(len(cross)) and bool(rel[-1] > 0)
    side = None
    if passed:
        k = a + cross[-1] + 1
        dx = H[k, 0] - C[0]
        side = ('base side' if dx < -0.05 else 'far side' if dx > 0.05 else
                'on path' if off[k] < 0.05 else
                'in plane, inside the circle' if ryz[k] < R - 0.05 else 'in plane, outside the circle')
    lv = np.flatnonzero(off[sl] >= 0.05)
    arc_off = arc_block = None; chord = None
    if len(lv):
        i0 = a + lv[0]
        rj = np.flatnonzero(off[i0:] < 0.05)
        if len(rj):
            i1 = i0 + rj[0]
            chord = bool(ryz[i0:i1 + 1].min() < R - 0.10)
            arc_off = float(np.degrees(th[i1] - th[i0]))
            if chord:
                arc_off = arc_off % 360.0
            phis = th[i0] + np.radians(np.arange(0.0, max(arc_off, 0.0) + 1e-9, 1.0))
            blk = surf(circle(phis), P[i0, b], b) < r_hand + D_SAFE
            arc_block = float(blk.sum())
    arc_skip = None if arc_off is None else max(0.0, arc_off - arc_block)
    after = np.flatnonzero(off[e1:] < 0.05)
    rejoin = float(after[0] * DT) if len(after) else None
    min_gap = float(gap[a:e1 + 1, :, b].min())
    moved = float(np.max(np.linalg.norm(P[a:e1 + 1, b] - P[a, b], axis=1)))
    left = bool(moved > 0.05 and np.min(surf(circle(np.radians(np.arange(0.0, 360.0, 2.0))), P[e1, b], b))
                >= r_hand + D_SAFE)
    off_max = float(off[sl].max())
    dev_ok = off_max <= d_req + DEV_ALLOW
    rej_ok = rejoin is not None and rejoin <= REJOIN_ALLOW
    if min_gap < D_SAFE:
        cls = 'unsafe'
    elif passed and dev_ok and (arc_skip or 0.0) <= ARC_ALLOW and rej_ok:
        cls = 'passage'
    elif passed:
        cls = 'passage_large_deviation'
    elif left and dev_ok and rej_ok:
        cls = 'yield'
    else:
        cls = 'blocked'
    censored = bool(rejoin is None and tg[e1] > tg[-1] - REJOIN_ALLOW)     # recovery window cut by the episode end
    out.append(dict(t0=e['t0'], t1=e['t1'], legacy_cls=e.get('cls'), cls=cls, censored=censored, passed=passed, side=side,
                    d_req=round(d_req, 3), off_max=round(off_max, 3), arc_off=None if arc_off is None else round(arc_off),
                    arc_block=None if arc_block is None else round(arc_block),
                    arc_skip=None if arc_skip is None else round(arc_skip), chord=chord,
                    rejoin_s=None if rejoin is None else round(rejoin, 2), min_gap=round(min_gap, 4), left=left,
                    toward_base_max=round(float(np.max(C[0] - H[sl, 0])), 3),
                    away_from_base_max=round(float(np.max(H[sl, 0] - C[0])), 3),
                    r_min=round(float(ryz[sl].min()), 3)))
print(json.dumps(out))
