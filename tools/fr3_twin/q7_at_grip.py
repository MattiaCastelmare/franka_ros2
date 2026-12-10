#!/usr/bin/env python3
"""10/12/2026: joint 7 (and all joints) at each DESCEND start and GRIP of a twin bag, with the offering hand: is the wrist at its limit?"""
import sys, json, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
js = [t for t in T if t.endswith('joint_states') and 'franka' not in t][:1] or [t for t in T if t.endswith('joint_states')][:1]
r.set_filter(rosbag2_py.StorageFilter(topics=js + ['/handover/grasp_phase', '/grasp_sim/offer']))
q, side = None, None
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp]))
    if tp.endswith('offer'): side = json.loads(m.data).get('side'); continue
    if tp.endswith('joint_states'):
        dd = dict(zip(m.name, m.position))
        if 'fr3_joint7' in dd: q = [dd[f'fr3_joint{i}'] for i in range(1, 8)]
        continue
    ph = m.data.split('|')[0]
    if ph in ('DESCEND', 'GRIP') and q is not None:
        print(f'{ts * 1e-9:.1f} hand {side} {ph:8s} q = {np.round(q, 2).tolist()}  (joint 7 limits +-2.90)')
