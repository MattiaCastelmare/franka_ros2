#!/usr/bin/env python3
"""12/12/2026: held / held without a push >= 30 N per run and per group. python3 tabella.py NAME=RUN,RUN NAME=RUN,..."""
import json, sys
from pathlib import Path
R = Path.home() / 'Desktop/franka_ros2/risultati'
for arg in sys.argv[1:]:
    name, runs = arg.split('=')
    tot = held = clean = 0
    per = []
    for r in runs.split(','):
        p = R / f'{r}.jsonl'
        if not p.exists():
            per.append(f'{r} -'); continue
        rows = [json.loads(l) for l in open(p)]
        h = sum(x['success'] for x in rows); c = sum(x['success'] and (x.get('bump_n') or 0) < 30 for x in rows)
        tot += len(rows); held += h; clean += c
        per.append(f'{r} {h}/{c}/{len(rows)}')
    if tot:
        print(f'{name:14s} held {held}/{tot} ({100 * held / tot:.0f} %), without push {clean}/{tot} ({100 * clean / tot:.0f} %)   [{", ".join(per)}]')
