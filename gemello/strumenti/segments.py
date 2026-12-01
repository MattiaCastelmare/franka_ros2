#!/usr/bin/env python3
"""The offer segments of the lab runs for the grasp twins (14/11/2026), the same for the FR3 and the KUKA.

A replayed window must be the person OFFERING, not the person reacting to the KUKA: after the KUKA took the object or gave up, the
real hand withdrew, and a replay that plays the withdrawal and then holds the hand there asks the robot to grasp a hand that has left
(13/11 replays: 0 / 32 held, half of them 'hand withdrawn'). As in HandoverSim (Chao et al., ICRA 2022: the DexYCB human motion played
until the hand comes to its handover pose, then held), a segment is the real hand (true_hand.py) from the CONFIRM (the person
has arrived; the twins make their own arrival onto the give pose) to the first of:
  - the start of the real DESCEND (the KUKA went for it: the person held there),
  - the start of the final withdrawal: when the palm ends 10 cm nearer the person (KUKA cell: +x) than its furthest reach of the
    last 3 s, the segment ends at that furthest reach (moves in the middle of the 13/11 follow protocol do not count),
  - the next RETURN / HOME / STOP / OFFER, at most 20 s;
then the replay holds the last pose (the person keeps offering). Segments shorter than 1.5 s are dropped.
  python3 segments.py <experiment_logs dir> <franka_replay dir> <out.json>"""
import json
import os
import sys

import numpy as np

logs, fr, out = sys.argv[1], sys.argv[2], sys.argv[3]
segs = []
for run in sorted(os.listdir(fr)):
    pj = os.path.join(logs, run, 'person.json')
    hn = os.path.join(fr, run, 'hand_true.npz')
    if not (os.path.exists(pj) and os.path.exists(hn)):
        continue
    ph = [(float(a), str(b)) for a, b in json.load(open(pj))['phases']]
    obj = json.load(open(os.path.join(fr, run, 'prep.json')))['object']
    z = np.load(hn)
    t, p = z['t'], z['p']
    r = p[:, 0]                                     # towards the person (KUKA base +x)
    last_b = -1e9
    for i, (tc, name) in enumerate(ph):
        if name != 'CONFIRM' or tc < last_b:   # the CONFIRM flickers (13/11: 50 of them in 10 s): one segment
            continue
        a = tc   # the CONFIRM: the person has arrived (the twins do their own arrival); before it the hand is still coming
        b, why = min(tc + 20.0, t[-1]), '20 s'
        for tn, nn in ph[i + 1:]:
            if nn in ('RETURN', 'HOME', 'STOP', 'OFFER'):
                if tn + 0.5 < b:
                    b, why = tn + 0.5, nn
                break
            if nn == 'DESCEND':
                if tn < b:
                    b, why = tn, 'real descent'
                break
        # the withdrawal at the end: the palm ends more than 10 cm nearer the person than its furthest reach of the last 3 s before the end
        k = np.flatnonzero((t >= max(tc, b - 3.0)) & (t <= b))
        if len(k) and why != 'real descent' and r[k[-1]] - r[k].min() > 0.10:
            b, why = float(t[k[np.argmin(r[k])]]), 'withdrawal'
        last_b = b
        if b - a >= 1.5:
            segs.append(dict(run=run, a=round(a, 2), b=round(float(b), 2), end=why, object=obj))
json.dump(segs, open(out, 'w'), indent=1)
from collections import Counter
print(len(segs), 'segments', Counter(s['end'] for s in segs), 'length s p50', np.median([s['b'] - s['a'] for s in segs]).round(1),
      'total', round(sum(s['b'] - s['a'] for s in segs)), 's')
for s in segs:
    print(s['run'][-6:], s['a'], s['b'], round(s['b'] - s['a'], 1), s['end'])
