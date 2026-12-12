#!/usr/bin/env python3
"""12/12/2026 (the user: "the same object sometimes taken and sometimes not: find the difference"): per object, the held and the failed
hand-overs of the given runs compared on what was offered and how the robot closed.
  python3 simili.py RUN [RUN...]
Per hand-over: offering hand side and offer mode, the grasp's approach against the palm normal (0 = straight down onto the palm), the
TCP at the close against the grasp point (the miss) and against the object's centre (off-centre), the closing width, the hand's sway."""
import json
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
R = Path.home() / 'Desktop/franka_ros2/risultati'


def features(t):
    f = {'side': t.get('hand_side'), 'offer': t.get('offer'), 'sway_mm': t.get('sway_mm'), 'width_mm': t.get('width_mm'),
         'tcp_obj_cm': t.get('tcp_object_cm'), 'close_s': t.get('close_s'), 'bump_n': t.get('bump_n')}
    g, tc, h = t.get('grasp_obj'), t.get('tcp_obj'), t.get('hand_obj')
    if g and h:
        a, n = np.asarray(g[1])[:, 2], np.asarray(h[1])[:, 2]
        f['tilt_deg'] = float(np.degrees(np.arccos(np.clip(-a @ n, -1, 1))))       # approach vs -palm normal
    if g and tc:
        d = np.asarray(tc[0]) - np.asarray(g[0])
        ax = np.asarray(g[1])[:, 2]
        f['miss_cm'] = 100 * float(np.linalg.norm(d))
        f['miss_side_cm'] = 100 * float(np.linalg.norm(d - (d @ ax) * ax))        # across the approach
        f['miss_close_cm'] = 100 * float(abs(d @ np.asarray(g[1])[:, 1]))          # along the closing direction
    return f


rows = defaultdict(list)
for run in sys.argv[1:]:
    for line in open(R / f'{run}.jsonl'):
        t = json.loads(line)
        rows[t['object']].append((bool(t['success']), features(t), run, t['n']))
num = ('tilt_deg', 'miss_cm', 'miss_side_cm', 'miss_close_cm', 'tcp_obj_cm', 'width_mm', 'sway_mm', 'close_s', 'bump_n')
print(f"{'object':12s} {'held':>5s}  " + '  '.join(f'{k:>13s}' for k in num) + '   right hand / palm offer')
for o, L in rows.items():
    for ok in (True, False):
        S = [f for s, f, *_ in L if s == ok]
        if not S:
            continue
        med = [np.nanmedian([np.nan if f.get(k) is None else f[k] for f in S]) for k in num]
        right = sum(f['side'] == 'r' for f in S)
        print(f"{o:12s} {'yes' if ok else 'NO':>5s}  " + '  '.join(f'{m:13.1f}' for m in med)
              + f"   {right}/{len(S)}, " + ','.join(sorted({str(f['offer']) for f in S})))
