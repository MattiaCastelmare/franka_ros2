#!/usr/bin/env python3
"""10/12/2026 (the user: "7 mm a side are enough if it is centred"): where the 1-2 cm off-centre closings come from. Per GRIP of a
twin bag: (1) how far the held object moved (tf grasp_sim_object, its centre) from the descent's start to the close, and (2) the
closing TCP's distance from the object's centre line, at the close.  python3 centre_error.py <bag> [<bag> ...]"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot


def reader(uri):
    try:
        r = rosbag2_py.SequentialCompressionReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except Exception:   # noqa: BLE001
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    return r


def M(tr):
    q, p = tr.rotation, tr.translation
    A = np.eye(4)
    A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    A[:3, 3] = [p.x, p.y, p.z]
    return A


moved, side, names = [], [], []
for uri in sys.argv[1:]:
    r = reader(uri)
    T = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/handover/grasp_phase', '/grasp_sim/held']))
    held = '?'
    fr, o_desc = {}, None

    def chain(n):
        A = np.eye(4)
        for _ in range(20):
            if n not in fr:
                return A
            p, X = fr[n]
            A = X @ A
            n = p
        return A

    while r.has_next():
        tp, d, ts = r.read_next()
        m = deserialize_message(d, get_message(T[tp]))
        if tp.endswith('held'):
            held = m.data or held
            continue
        if tp.endswith('phase'):
            ph = m.data.split('|')[0]
            if 'grasp_sim_object' not in fr or 'fr3_hand_tcp' not in fr:
                continue
            O = chain('grasp_sim_object')
            if ph == 'DESCEND':
                o_desc = O[:3, 3].copy()
            elif ph == 'GRIP' and o_desc is not None:
                moved.append(float(np.linalg.norm(O[:2, 3] - o_desc[:2])))
                tcp = chain('fr3_hand_tcp')
                e = tcp[:3, 3] - O[:3, 3]                       # TCP from the object's centre, sideways of the approach
                ap = tcp[:3, 2]
                side.append(float(np.linalg.norm(e - (e @ ap) * ap)))
                names.append(held)
                o_desc = None
            continue
        for x in m.transforms:
            fr[x.child_frame_id] = (x.header.frame_id, M(x.transform))
mv, sd = np.array(moved), np.array(side)
print(f'GRIPs {len(mv)}: object moved from the descent start to the close: median {100 * np.median(mv):.1f} cm, p75 {100 * np.percentile(mv, 75):.1f}, p90 {100 * np.percentile(mv, 90):.1f}')
print(f'TCP sideways of the object centre at the close: median {100 * np.median(sd):.1f} cm, p75 {100 * np.percentile(sd, 75):.1f}, p90 {100 * np.percentile(sd, 90):.1f}')
import collections
by = collections.defaultdict(list)
for n_, v_ in zip(names, side):
    by[n_].append(v_)
print('per object, TCP sideways of the centre at the close (cm):', {k: [round(100 * x, 1) for x in v] for k, v in sorted(by.items())})
