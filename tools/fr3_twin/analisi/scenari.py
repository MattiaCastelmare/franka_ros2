#!/usr/bin/env python3
"""13/12/2026 (the user: "the same object sometimes taken and sometimes not: why"): the same offer (seed, object, repetition: the
trial key) played by several variants of the pipeline. An offer that fails in every variant is hard because of the offer; one that
fails only in some is chance (the twin is chaotic: a small change moves every later trial). Per object: how many offers are hard,
easy, mixed, and what the hard ones have in common.   python3 scenari.py VARIANT=RUN5,RUN6,RUN7,RUN8 ...  (the same seeds in order)"""
import json
import sys
from collections import defaultdict
from pathlib import Path
import numpy as np
R = Path.home() / 'Desktop/franka_ros2/risultati'
sc = defaultdict(dict)
for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    for seed, run in enumerate(runs.split(',')):
        for line in open(R / f'{run}.jsonl'):
            t = json.loads(line)
            sc[(seed, t['key'])][name] = t
nv = len(sys.argv) - 1
by = defaultdict(lambda: {'easy': [], 'mixed': [], 'hard': []})
for k, d in sc.items():
    if len(d) < nv:
        continue
    t0 = next(iter(d.values()))
    n_ok = sum(t['success'] for t in d.values())
    cls = 'easy' if n_ok == nv else 'hard' if n_ok == 0 else 'mixed'
    by[t0['object']][cls].append((k, d, n_ok))
print(f'{nv} variants; per object: offers held by all / by some / by none')
for o, c in by.items():
    def desc(L):
        if not L:
            return '-'
        T = [next(iter(d.values())) for _, d, _ in L]
        g = np.array([t['give'] for t in T])
        return (f"right {sum(t['hand_side'] == 'r' for t in T)}/{len(T)}, offer {sorted({t['offer'] for t in T})}, "
                f"palm dist {np.median(np.hypot(g[:, 0], g[:, 1])):.2f} m, height {np.median(g[:, 2]):.2f}, sway {np.median([t.get('sway_mm', 0) for t in T]):.1f} mm")
    print(f"{o:12s} all {len(c['easy']):2d} | some {len(c['mixed']):2d} | none {len(c['hard']):2d}")
    print(f"   held by none: {desc(c['hard'])}")
    print(f"   held by all:  {desc(c['easy'])}")
    for k, d, n in c['hard']:
        why = sorted({t['outcome'].split(' (')[0] for t in d.values()})
        print(f"     seed {k[0]} key {k[1]}: {why}")
