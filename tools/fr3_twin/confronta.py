#!/usr/bin/env python3
"""confronta.py <old prefix> <new prefix>: every goal of the two runs side by side (punteggio.sh), each change marked better /
WORSE, so that a gain in one place never hides a loss in another (the user, 10/12/2026)."""
import re
import subprocess
import sys

import os
S = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'punteggio.sh')
# metric: (regex on the punteggio output, True when higher is better)
M = {'held %': (r'held \d+/\d+ \((\d+) %\)', True),
     'contact %': (r'contact \(bench: < 5 mm\) \d+ \((\d+) %\)', False),
     're-offer %': (r'trials with a re-offer \d+ \((\d+) %\)', False),
     'hand >15 N (trials)': (r'hand >15 N (\d+)', False),
     'max hand force N': (r'max (\d+) N', False),
     'close >10 s': (r'close >10 s (\d+)', False),
     'closed empty': (r'closed empty (\d+)', False),
     'no grasp': (r'no grasp (\d+)', False),
     'dropped': (r'dropped (\d+)', False),
     'reflex': (r'reflex (\d+)', False),
     'still->close median s': (r'median ([\d.]+)', False),
     'SCORE': (r'= (-?[\d.]+)\s+\(bench', True)}


def run(p):
    out = subprocess.run([S, p, p], capture_output=True, text=True).stdout
    return {k: (float(m.group(1)) if (m := re.search(rx, out)) else None) for k, (rx, _) in M.items()}


T = {'held %': ('>=', 86), 'contact %': ('<=', 3), 're-offer %': ('<=', 8), 'closed empty': ('<=', 0), 'no grasp': ('<=', 0),
     'still->close median s': ('<', 5), 'close >10 s': ('<=', 0), 'SCORE': ('>=', 72.8)}   # the user's goals (bench numbers)
a, b = run(sys.argv[1]), run(sys.argv[2])
print(f'{"goal":24s} {sys.argv[1]:>10s} {sys.argv[2]:>10s}  change   target')
for k, (_, up) in M.items():
    x, y = a[k], b[k]
    tag = ''
    if x is not None and y is not None and x != y:
        tag = 'better' if (y > x) == up else 'WORSE'
    tg = ''
    if k in T and y is not None:
        op, v = T[k]
        ok = {'>=': y >= v, '<=': y <= v, '<': y < v}[op]
        tg = f'{op} {v}  ' + ('OK' if ok else 'not yet')
    print(f'{k:24s} {str(x):>10s} {str(y):>10s}  {tag:7s}  {tg}')
