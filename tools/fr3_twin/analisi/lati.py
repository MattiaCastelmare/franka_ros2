#!/usr/bin/env python3
"""13/12/2026 (the user: "the right hand offers in a less simple way"): per group of twin runs, the right and the left hand apart:
held, held on the palm objects (mouse, ball, cube, box, can), pushes >= 30 N, and the closing direction against the giver's fingers
(0 deg = along the fingers, 90 = across) of the palm objects.  python3 lati.py NAME=RUN,RUN ..."""
import json
import sys
from pathlib import Path
import numpy as np
R = Path.home() / 'Desktop/franka_ros2/risultati'
PALM = ('mouse', 'ball', 'cube', 'box', 'can')


def closing_vs_fingers(t):
    g, h = t.get('grasp_obj'), t.get('hand_obj')
    if not g or not h:
        return None
    y = np.asarray(h[1]).T @ np.asarray(g[1])[:, 1]
    return float(np.degrees(np.arctan2(abs(y[1]), abs(y[0]))))


for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    L = [json.loads(l) for r in runs.split(',') for l in open(R / f'{r}.jsonl')]
    out = []
    for side in 'rl':
        S = [t for t in L if t.get('hand_side') == side]
        P = [t for t in S if t['object'] in PALM]
        a = [closing_vs_fingers(t) for t in P]
        a_ok = [x for x, t in zip(a, P) if x is not None and t['success']]
        a_ko = [x for x, t in zip(a, P) if x is not None and not t['success']]
        out.append(f"{'right' if side == 'r' else 'left'} {sum(t['success'] for t in S)}/{len(S)} "
                   f"(palm objects {sum(t['success'] for t in P)}/{len(P)}, pushes>=30 {sum(t.get('bump_n', 0) >= 30 for t in S)}, "
                   f"closing vs fingers held {np.median(a_ok) if a_ok else float('nan'):.0f} / failed {np.median(a_ko) if a_ko else float('nan'):.0f} deg)")
    print(f'{name:10s} ' + ' | '.join(out))
