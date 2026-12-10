#!/usr/bin/env python3
"""10/12/2026: the twin's TRUE hand (/grasp_sim/hand_actual) during each DESCEND: is the person's hand really moving when the brain
aborts for 'hand moved'?  python3 hand_true_descent.py <twin bag dir>"""
import sys, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialCompressionReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/grasp_sim/hand_actual', '/handover/grasp_phase']))
A, P = [], []
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp]))
    if tp.endswith('phase'): P.append((ts * 1e-9, m.data.split('|')[0]))
    else: A.append([ts * 1e-9] + list(m.data[:3]))
A = np.array(A)
for i, (t, ph) in enumerate(P):
    if ph != 'DESCEND': continue
    t1 = P[i + 1][0] if i + 1 < len(P) else t + 3
    w = A[(A[:, 0] >= t) & (A[:, 0] < t1)]
    if len(w) < 5: continue
    v = np.linalg.norm(np.diff(w[:, 1:4], axis=0), axis=1) / np.maximum(np.diff(w[:, 0]), 1e-3)
    print(f'DESCEND {t:.1f} -> {P[i + 1][1] if i + 1 < len(P) else "?"} {t1 - t:.2f} s | true hand speed p50 {np.median(v):.3f} '
          f'p90 {np.percentile(v, 90):.3f} m/s, drift {100 * np.linalg.norm(w[-1, 1:3] - w[0, 1:3]):.1f} cm')
