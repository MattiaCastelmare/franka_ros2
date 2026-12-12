#!/usr/bin/env python3
"""9/12 (the user: tracker, mask and rates of the twin must be at least those of the real KUKA runs). Rates of the perception
topics in a bag: count, rate on the header stamps (sim time) and on the record time (wall), frame interval p50 / p95.
  python3 misura_hz.py <bag dir> [topic substrings...]"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

path = sys.argv[1]
keys = sys.argv[2:] or ['hand_tracking_raw', 'hand_object', 'camera_info', 'object_mask', 'hand_state', 'grasp_pose', 'joint_states']
r = rosbag2_py.SequentialReader()
fmt = 'mcap' if path.endswith('.mcap') else ''
r.open(rosbag2_py.StorageOptions(uri=path, storage_id=fmt), rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = [t for t in types if any(k in t for k in keys)]
st, rec = {t: [] for t in want}, {t: [] for t in want}
r.set_filter(rosbag2_py.StorageFilter(topics=want))
while r.has_next():
    t, d, ts = r.read_next()
    rec[t].append(ts * 1e-9)
    try:
        m = deserialize_message(d, get_message(types[t]))
        h = getattr(m, 'header', None)
        if h is not None:
            st[t].append(h.stamp.sec + 1e-9 * h.stamp.nanosec)
    except Exception:
        pass
for t in sorted(want):
    b = np.array(rec[t]); a = np.array(st[t])
    if len(b) < 3:
        continue
    line = f'{t:55s} n {len(b):6d}  wall {((len(b) - 1) / (b[-1] - b[0])):6.1f} Hz'
    if len(a) > 3 and a[-1] > a[0]:
        d = np.diff(np.sort(a))
        line += f'  stamp {((len(a) - 1) / (a[-1] - a[0])):6.1f} Hz  dt p50 {1e3 * np.median(d):5.1f} p95 {1e3 * np.percentile(d, 95):6.1f} ms'
    print(line)
