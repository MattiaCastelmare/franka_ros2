#!/usr/bin/env python3
"""Per run of segments.json (14/11/2026): twin_windows.sh (TW_WINDOWS, TW_NWIN) and hand_true_fr.npz = the real hand turned into the FR3
cell (as hand_replay_kuka.py: -90 deg about z, so that person -> hand is +y for the FR3 as -x was for the KUKA). The FR3 cell replay
shifts each window onto the trial's give position (grasp_sim.abs_at): the real motion around a reachable offer."""
import json, os, sys
from collections import defaultdict
import numpy as np
fr = sys.argv[1]
segs = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'segments.json')))
by = defaultdict(list)
for s in segs:
    by[s['run']].append(f"{s['a']}:{s['b']}")
R = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
for run, w in by.items():
    d = os.path.join(fr, run)
    open(os.path.join(d, 'twin_windows.sh'), 'w').write(f'TW_WINDOWS="{",".join(w)}"\nTW_NWIN={len(w)}\n')
    z = dict(np.load(os.path.join(d, 'hand_true.npz')))
    for k in ('p', 'n', 'l', 'p_tracker'):
        if k in z:
            z[k] = z[k] @ R.T
    np.savez(os.path.join(d, 'hand_true_fr.npz'), **z)
    print(run, len(w), 'windows')
