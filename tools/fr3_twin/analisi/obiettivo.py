#!/usr/bin/env python3
"""12/12/2026 (the user's target: "85 % held, the grasps within 5 s for the most part"): per group of twin runs, held, held within 5 s
(the closing that held, from the hand's arrival), the times. python3 obiettivo.py NAME=RUN,RUN ..."""
import json, sys
from pathlib import Path
import numpy as np
R = Path.home() / 'Desktop/franka_ros2/risultati'
for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    n = held = fast = 0
    T = []
    for r in runs.split(','):
        for x in map(json.loads, open(R / f'{r}.jsonl')):
            n += 1
            if not x['success']:
                continue
            held += 1
            c = [p[0] for p in x['phases'] if p[1] == 'CLOSE']
            t = (x.get('close_s') or 0.0) + ((c[-1] - c[0]) if c else 0.0)   # to the closing that held
            T.append(t)
            fast += t <= 5.0
    T = np.array(T)
    print(f'{name:10s} held {held}/{n} ({100 * held / n:.0f} %) | held within 5 s {fast}/{n} ({100 * fast / n:.0f} %) | '
          f'time of the held ones: mean {T.mean():.1f} s, median {np.median(T):.1f}, p90 {np.percentile(T, 90):.1f}')
