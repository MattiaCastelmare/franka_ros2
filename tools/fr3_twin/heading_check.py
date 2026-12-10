#!/usr/bin/env python3
"""10/12/2026 (the user: "it closes on the corners; with the evaluator 86 %"): for each GRIP of a twin bag, the closing axis of
(a) the last published grasp (/handover/grasp_pose) and (b) the real TCP (tf fr3_hand_tcp), in the held object's frame: the angle to
the nearest object face normal (x or y axis of the object; 0 = across two faces, 45 = on the corners) and between (a) and (b).
python3 heading_check.py <bag>"""
import sys, json, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/handover/grasp_phase', '/handover/grasp_pose', '/grasp_sim/held']))
fr, held, gp, ph = {}, None, None, ''
def M(tr):
    q, p = tr.rotation, tr.translation; A = np.eye(4); A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); A[:3, 3] = [p.x, p.y, p.z]; return A
def chain(n):
    A = np.eye(4)
    for _ in range(20):
        if n not in fr: return A
        p, X = fr[n]; A = X @ A; n = p
    return A
def face_angle(c, Ro):
    v = Ro.T @ c
    return float(np.degrees(np.arccos(min(1.0, max(abs(v[0]), abs(v[1]), abs(v[2]))))))
desc = None
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp])); t = ts * 1e-9
    if tp.endswith('held'): held = m.data or held; continue
    if tp.endswith('grasp_pose'):
        q = m.pose.orientation; gp = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); continue
    if tp.endswith('phase'):
        new = m.data.split('|')[0]
        if new == 'DESCEND':
            desc = gp
        if new == 'GRIP' and 'grasp_sim_object' in fr and gp is not None:
            Ro = chain('grasp_sim_object')[:3, :3]; Rt = chain('fr3_hand_tcp')[:3, :3]
            a_pub = face_angle(gp[:, 1], Ro); a_desc = face_angle(desc[:, 1], Ro) if desc is not None else float('nan'); a_tcp = face_angle(Rt[:, 1], Ro)
            dpt = float(np.degrees(np.arccos(min(1.0, abs(gp[:, 1] @ Rt[:, 1])))))
            print(f'{t:.1f} {held:12s} closing axis off a face normal: grasp at DESCEND {a_desc:4.0f} deg, last grasp {a_pub:4.0f}, real TCP {a_tcp:4.0f}; '
                  f'TCP vs last grasp {dpt:4.0f} deg')
        ph = new
        continue
    for x in m.transforms: fr[x.child_frame_id] = (x.header.frame_id, M(x.transform))
