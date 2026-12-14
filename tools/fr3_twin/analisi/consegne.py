#!/usr/bin/env python3
"""13/12/2026: robot-to-human (GRASP_SIM_R2H) outcomes of twin runs. python3 consegne.py NAME=RUN,RUN [NAME=RUN,...]
'released before presenting' = the object lost before the give (the human-to-robot grasp lost it): counted apart, not a give."""
import collections, json, re, sys
from pathlib import Path
import numpy as np

R = Path.home() / 'Desktop/franka_ros2/risultati'
OK = ('given', 'given (on the palm)', 'kept (no take)')
for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    c, rel, peak = collections.Counter(), [], []
    for run in runs.split(','):
        for line in open(R / f'{run}.log', errors='replace'):
            m = re.search(r'trial (\d+) R2H: ([^,]+), take -> open (\S+) s, peak ([\d.]+) N', line)
            if m:
                k = m.group(2)
                # 14/12: the scoring before the height rule (grasp_sim 'taken = up and within 0.30 m of the hand'): rescored here
                z = re.search(r'object at z ([\d.]+) m, (\d+) cm from the hand \((\d+) cm when taken\)', line)
                if k == 'dropped' and z and float(z.group(1)) > 0.15 and int(z.group(2)) < 30:
                    k = 'given'
                c[k] += 1
                if m.group(3) != 'None':
                    rel.append(float(m.group(3)))
                if k in ('given', 'given (on the palm)'):
                    peak.append(float(m.group(4)))
    lost = c.pop('released before presenting', 0)
    n, ok = sum(c.values()), sum(c[k] for k in OK)
    print(f'{name}: {ok}/{n} gives right ({100 * ok / max(n, 1):.0f} %) | ' + ', '.join(f'{k} {v}' for k, v in c.most_common())
          + f' | lost before the give {lost} | take->open median {np.median(rel) if rel else float("nan"):.2f} s'
          + f' | peak force median {np.median(peak) if peak else float("nan"):.0f} N, p90 {np.percentile(peak, 90) if peak else float("nan"):.0f} N')
