#!/usr/bin/env python3
"""12/12/2026: why each failed hand-over of a twin run failed: offer, phases, the gate's waits (with the 12/12 diagnostics), descents and
how they ended, pushes. python3 perche.py RUN [RUN...] [--all]"""
import re, sys, collections
from pathlib import Path
R = Path.home() / 'Desktop/franka_ros2/risultati'
allt = '--all' in sys.argv
for run in [a for a in sys.argv[1:] if not a.startswith('--')]:
    L = open(R / f'{run}.log', errors='replace').read().splitlines()
    seg, offer = [], ''
    for l in L:
        m = re.search(r'\[grasp_sim\]: trial (\d+)/\d+: (.*)', l)
        if m:
            seg, offer = [], m.group(2)
            continue
        m = re.search(r'\[grasp_sim\]: trial (\d+) (\S+): (\w+)(.*)', l)
        if not m:
            seg.append(l)
            continue
        if m.group(3) == 'SUCCESS' and not allt:
            continue
        bump = re.search(r'object bumped ([\d.]+) N', l)
        c = collections.Counter()
        diag = []
        for s in seg:
            w = re.search(r'grasp waits: ([^(]*)(\(.*\))?', s)
            if w:
                c[w.group(1).strip()] += 1
                if w.group(2) and len(diag) < 2:
                    diag.append(w.group(2)[:200])
        ph = [re.search(r'\]: (\w+) -> (\w+)(?: \((.*?)\))?$', s) for s in seg if re.search(r'handover_manager\]: \w+ -> \w+', s)]
        ph = [f'{p.group(2)}' + (f'({p.group(3)[:50]})' if p.group(2) in ('RETURN', 'FOLLOW') and p.group(3) else '') for p in ph if p]
        dec = [re.search(r'the first (.*?) hand', s).group(1) for s in seg if 'rules_mode: decided ' in s and 'the first' in s]
        bl = [re.search(r'blocked: .*?: (.*)', s).group(1) for s in seg if 'blocked:' in s]
        bp = [re.search(r'BUMP (.*?), sim', s).group(1) for s in seg if 'BUMP ' in s]
        print(f'{run} t{m.group(1)} {m.group(2)} {m.group(3)} | {offer} | push {bump.group(1) if bump else "?"} N | {m.group(4)[1:60]}')
        print(f'   phases: {" > ".join(ph[:16])}')
        if c: print(f'   waits: {dict(c)}')
        for d in diag: print(f'   diag: {d}')
        if dec: print(f'   decided: {dec[:4]}')
        if bl: print(f'   blocked: {bl[:3]}')
        if bp: print(f'   bumps: {bp[:4]}')
