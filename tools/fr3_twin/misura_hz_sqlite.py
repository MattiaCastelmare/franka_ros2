#!/usr/bin/env python3
"""9/12/2026: rates of topics in a ROS 2 sqlite bag even without metadata.yaml (a recorder stopped hard): the record times of
the messages table. Rate = (n - 1) / span; also the rate over the active part (gaps over 1 s removed).
  python3 misura_hz_sqlite.py <bag dir or .db3> [topic substrings...]"""
import glob
import os
import sqlite3
import sys

import numpy as np

p = sys.argv[1]
db = p if p.endswith('.db3') else glob.glob(os.path.join(p, '*.db3'))[0]
keys = sys.argv[2:]
c = sqlite3.connect(db)
for tid, name in c.execute('select id, name from topics order by name'):
    if keys and not any(k in name for k in keys):
        continue
    t = np.array([r[0] for r in c.execute('select timestamp from messages where topic_id = ? order by timestamp', (tid,))]) * 1e-9
    if len(t) < 3:
        continue
    d = np.diff(t)
    act = d[d < 1.0]
    print(f'{name:40s} n {len(t):6d}  rate {(len(t) - 1) / (t[-1] - t[0]):6.1f} Hz  active {len(act) / max(act.sum(), 1e-9):6.1f} Hz  '
          f'dt p50 {1e3 * np.median(d):6.1f} p95 {1e3 * np.percentile(d, 95):7.1f} ms')
