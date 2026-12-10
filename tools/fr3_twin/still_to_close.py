#!/usr/bin/env python3
"""10/12/2026 (the user: "count the time from when the hand has settled and is still, some noise is fine"): per grasp, the time from
the hand settling (the tracked palm, /handover/hand_state, under STILL_V for STILL_S, after the look started: CONFIRM) to the
gripper closing (KUKA: PUSH or GRIP; FR3: GRIP). The same rule on KUKA lab bags (plain) and FR3 twin bags (zstd per message).
  python3 still_to_close.py <bag> [<bag> ...]   -> one line per grasp and the median"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

STILL_V, STILL_S = 0.05, 0.3


def reader(uri):
    try:
        r = rosbag2_py.SequentialCompressionReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except Exception:   # noqa: BLE001  a plain bag
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    return r


def palm_of(m):
    for name in ('palm', 'palm_position', 'position'):
        p = getattr(m, name, None)
        if p is not None and hasattr(p, 'x'):
            return np.array([p.x, p.y, p.z])
        if p is not None and hasattr(p, 'position'):
            return np.array([p.position.x, p.position.y, p.position.z])
    return None


out = []
for uri in sys.argv[1:]:
    try:
        r = reader(uri)
    except Exception:   # noqa: BLE001  not a bag (a run without one)
        continue
    T = {t.name: t.type for t in r.get_all_topics_and_types()}
    topics = [t for t in ('/handover/hand_state', '/handover/grasp_phase') if t in T]
    if len(topics) < 2:
        print(uri, 'missing topics', topics)
        continue
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    P, ph, look_t, still_t, run_t, prev = [], '', None, None, None, None
    while r.has_next():
        tp, d, ts = r.read_next()
        t = ts * 1e-9
        m = deserialize_message(d, get_message(T[tp]))
        if tp.endswith('grasp_phase'):
            new = m.data.split('|')[0]
            if new == 'CONFIRM' and ph in ('HOME', 'RETURN', ''):
                look_t, still_t, run_t = t, None, None
            if new in ('PUSH', 'GRIP') and look_t is not None and still_t is not None:
                out.append((uri.rstrip('/').split('/')[-1], t - still_t))
                look_t = still_t = None
            if new in ('HOME',):
                look_t = still_t = None
            ph = new
            continue
        p = palm_of(m)
        if p is None or not np.all(np.isfinite(p)) or np.linalg.norm(p) < 1e-6:
            continue
        if prev is not None and t > prev[0]:
            v = float(np.linalg.norm(p - prev[1])) / (t - prev[0])
            P.append((t, v))
        prev = (t, p)
        if look_t is not None and still_t is None:
            w = [v for tt, v in P if t - tt <= STILL_S]
            if len(w) >= 3 and float(np.median(w)) < STILL_V:
                still_t = t - STILL_S
for name, dt in out:
    print(f'{name} {dt:.1f}')
if out:
    v = np.array([x[1] for x in out])
    print(f'N {len(v)}  p10 {np.percentile(v, 10):.1f}  p25 {np.percentile(v, 25):.1f}  median {np.median(v):.1f}  p75 {np.percentile(v, 75):.1f} s')
