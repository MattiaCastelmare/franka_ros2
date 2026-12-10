#!/usr/bin/env python3
"""10/12/2026: from GRIP to 2 s after, the held object's position in the TCP frame (tf) every 0.1 s, the gripper opening and the
person's hand force: when and how does the object leave the gripper?  python3 drop_trace.py <bag> [n-th GRIP]"""
import sys, json, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/handover/grasp_phase', '/grasp_sim/hand_force', '/grasp_sim/offer', '/grasp_sim/held', '/NS_1/franka/joint_states', '/NS_1/joint_states']))
fr, grips, side, hf, out, t0, k, last = {}, 0, None, 0.0, [], None, int(sys.argv[2]) if len(sys.argv) > 2 else 1, -1
def M(tr):
    q, p = tr.rotation, tr.translation; A = np.eye(4); A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); A[:3, 3] = [p.x, p.y, p.z]; return A
def chain(n):
    A = np.eye(4)
    for _ in range(20):
        if n not in fr: return A
        p, X = fr[n]; A = X @ A; n = p
    return A
ph = ''
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp])); t = ts * 1e-9
    if tp.endswith('offer'): side = json.loads(m.data).get('side'); continue
    if tp.endswith('hand_force'): hf = float(max(m.data)) if len(m.data) else 0.0; continue
    if tp.endswith('held'): heldn = m.data or globals().get('heldn'); continue
    if tp.endswith('joint_states'):
        dd = dict(zip(m.name, m.position))
        if 'fr3_finger_joint1' in dd: wid = 1000 * (dd['fr3_finger_joint1'] + dd.get('fr3_finger_joint2', dd['fr3_finger_joint1']))
        continue
    if tp.endswith('phase'):
        ph = m.data.split('|')[0]
        if ph == 'GRIP':
            grips += 1
            if grips == k: t0 = t
        continue
    for x in m.transforms: fr[x.child_frame_id] = (x.header.frame_id, M(x.transform))
    if t0 is not None and t0 <= t <= t0 + 4.0 and t - last >= 0.1 and 'fr3_hand_tcp' in fr and 'grasp_sim_object' in fr:
        last = t
        rel = np.linalg.inv(chain('fr3_hand_tcp')) @ chain('grasp_sim_object')
        out.append(f'+{t - t0:4.1f} s {ph:7s} object in TCP frame {np.round(100 * rel[:3, 3], 1)} cm, opening {globals().get("wid", float("nan")):5.1f} mm, hand force {hf:6.1f} N')
print(f'GRIP #{k} (hand {side}, {globals().get("heldn")})'); print('\n'.join(out))
