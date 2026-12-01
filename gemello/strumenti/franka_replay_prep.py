#!/usr/bin/env python3
"""Inputs of the FR3 replay of a lab run (13/11/2026, the user: "the FR3 given the same inputs as the KUKA, to work on it too").
  python3 franka_replay_prep.py <run log dir> <out dir> [D405 grasp dump dir]
From <run log dir>/person.npz / person.json (written by run_report.py): the palm of the run with its orientation (KUKA base_link =
the FR3 base in the KUKA-cell simulation), the attempts (one window per CONFIRM: 1 s before it, to the next RETURN / HOME / STOP /
OFFER + 0.5 s, at most 20 s). From the dumps (if any): the object in the hand (centre and long axis in the hand frame, sizes from the
visible points; thickness at least 0.8 x the width: the D405 sees one side). Writes <out>/hand.npz and <out>/env.sh."""
import glob
import json
import os
import sys

import numpy as np

run, out = sys.argv[1], sys.argv[2]
dumps = sys.argv[3] if len(sys.argv) > 3 else ''
os.makedirs(out, exist_ok=True)
z = np.load(os.path.join(run, 'person.npz'))
info = json.load(open(os.path.join(run, 'person.json')))
t, P, N, Lg = z['t'], z['palm'], z['normal'], z['longitudinal']
np.savez(os.path.join(out, 'hand.npz'), t=t, p=P, n=N, l=Lg, ok=np.ones(len(t), bool), inw=np.ones(len(t), bool))

ph = [(float(a), str(b)) for a, b in info['phases']]
wins = []
for i, (tc, name) in enumerate(ph):
    if name != 'CONFIRM':
        continue
    end = next((tt for tt, nn in ph[i + 1:] if nn in ('RETURN', 'HOME', 'STOP', 'OFFER')), tc + 20.0)
    a, b = max(t[0], tc - 1.0), min(t[-1], end + 0.5, tc + 20.0)
    if b - a > 2.0:
        wins.append((round(a, 2), round(b, 2)))

obj = dict(dims=(0.03, 0.03, 0.10), offset=(0.08, 0.0, 0.04), axis=(1.0, 0.0, 0.0), posture='pinch', n=0)
files = sorted(glob.glob(os.path.join(dumps, '*.npz'))) if dumps else []
t0 = float(info.get('t0_bag', 0.0))
offs, axes, L1, L2, L3 = [], [], [], [], []
for f in files:
    tf = float(os.path.basename(f)[:-4]) - t0
    i = int(np.searchsorted(t, tf))
    if i <= 0 or i >= len(t) or abs(t[i] - tf) > 0.1:
        continue
    d = np.load(f)
    o = d['obj'].astype(float)
    if len(o) < 50:
        continue
    nz = N[i] / np.linalg.norm(N[i])
    lx = Lg[i] - (Lg[i] @ nz) * nz
    lx /= np.linalg.norm(lx)
    Rh = np.stack([lx, np.cross(nz, lx), nz])  # base -> hand frame rows
    oc = o.mean(0)
    _, _, vt = np.linalg.svd(o - oc, full_matrices=False)
    pr = (o - oc) @ vt.T
    ax = vt[0] if vt[0] @ (oc - P[i]) > 0 else -vt[0]
    offs.append(Rh @ (oc - P[i]))
    axes.append(Rh @ ax)
    L1.append(np.ptp(np.percentile(pr[:, 0], [2, 98])))
    L2.append(np.ptp(np.percentile(pr[:, 1], [2, 98])))
    L3.append(np.ptp(np.percentile(pr[:, 2], [2, 98])))
if offs:
    a = np.median(axes, 0)
    a /= np.linalg.norm(a)
    length, width, thick = float(np.median(L1)), float(np.median(L2)), float(np.median(L3))
    thick = max(thick, 0.8 * width)
    off = np.median(offs, 0)
    obj = dict(dims=(round(width, 4), round(thick, 4), round(length, 4)), offset=tuple(np.round(off, 4)), axis=tuple(np.round(a, 4)),
               posture='pinch' if off[0] > 0.06 else 'cup', n=len(offs))
json.dump(dict(windows=wins, object=obj), open(os.path.join(out, 'prep.json'), 'w'), indent=1)
with open(os.path.join(out, 'env.sh'), 'w') as f:
    f.write(f'WINDOWS="{",".join(f"{a}:{b}" for a, b in wins)}"\n')
    f.write(f'NWIN={len(wins)}\n')
    f.write(f'MEASURED="{obj["dims"][0]},{obj["dims"][1]},{obj["dims"][2]},{obj["posture"]}"\n')
    f.write(f'IN_HAND="lab_measured:{",".join(str(x) for x in obj["offset"])},{",".join(str(x) for x in obj["axis"])}"\n')
print(f'{len(wins)} attempts {wins}; object {obj}')
