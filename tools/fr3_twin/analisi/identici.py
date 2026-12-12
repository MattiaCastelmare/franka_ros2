#!/usr/bin/env python3
"""Two twin runs of the same seed, hand-over by hand-over: identical (object, outcome, closing time, push, clearance, phases) or not.
The check of a refactoring (lockstep: the same code behaviour gives the same run).  python3 identici.py RUN_A RUN_B"""
import json
import sys
from pathlib import Path
R = Path.home() / 'Desktop/franka_ros2/risultati'
KEYS = ('object', 'success', 'outcome', 'close_s', 'bump_n', 'clearance_cm', 'hand_force_max_n')
a, b = ([json.loads(l) for l in open(R / f'{x}.jsonl')] for x in sys.argv[1:3])
diff = 0
for x, y in zip(a, b):
    d = [k for k in KEYS if x.get(k) != y.get(k)] + (['phases'] if [p[1] for p in x['phases']] != [p[1] for p in y['phases']] else [])
    if d:
        diff += 1
        print(f"t{x['n']:02d} {x['object']}: different {d} | {[x.get(k) for k in d if k != 'phases']} vs {[y.get(k) for k in d if k != 'phases']}")
print(f'{sys.argv[1]} vs {sys.argv[2]}: {len(a) - diff} of {len(a)} identical' + ('' if len(a) == len(b) else f' (lengths {len(a)} / {len(b)})'))
