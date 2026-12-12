#!/usr/bin/env python3
"""11/12/2026: one line per hand-over of the twin: held, pushes, force on the hand while taking / after closing, the rule's grasp."""
import json, re, sys
from pathlib import Path
R = Path.home() / 'Desktop/franka_ros2/risultati'; n = k = 0
for f in sys.argv[1:]:
    rules = {}
    cur = []
    for l in open(R / f'{f}.log', errors='replace'):
        m = re.search(r'RULE (\w+): (.*)', l)
        if m: cur.append(re.sub(r', TCP.*', '', m.group(2)))
        m = re.search(r'\[grasp_sim\]: trial (\d+) \S+: ', l)
        if m: rules[int(m.group(1))] = cur; cur = []
    for i, l in enumerate(open(R / f'{f}.jsonl'), 1):
        r = json.loads(l); n += 1; k += r['success']
        print(r['object'].ljust(12), 'PRESO' if r['success'] else 'NO   ', f"spinta {r.get('bump_n') or 0:5.1f} | mano {r.get('hand_force_take_n') or 0:4.0f} -> dopo {r.get('hand_force_release_n') or 0:5.0f} N |", (rules.get(i) or ['-'])[-1], '' if r['success'] else '| ' + r['outcome'][:45])
print(f'presi {k}/{n}')
