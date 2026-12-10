#!/usr/bin/env python3
"""10/12/2026: the held object in the hand's frame (tf grasp_sim_hand -> grasp_sim_object) per offer and hand side, from a twin bag."""
import sys, json, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/grasp_sim/offer', '/handover/grasp_phase']))
fr, side, out, ph, last = {}, None, {}, '', -1
def M(tr):
    q, p = tr.rotation, tr.translation; A = np.eye(4); A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); A[:3, 3] = [p.x, p.y, p.z]; return A
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp])); t = ts * 1e-9
    if tp.endswith('offer'): side = json.loads(m.data).get('side'); continue
    if tp.endswith('phase'): ph = m.data.split('|')[0]; continue
    for x in m.transforms: fr[x.child_frame_id] = (x.header.frame_id, M(x.transform))
    if ph == 'CONFIRM' and 'grasp_sim_hand' in fr and 'grasp_sim_object' in fr and t - last > 0.5:
        last = t
        H, O = fr['grasp_sim_hand'][1], fr['grasp_sim_object'][1]
        rel = np.linalg.inv(H) @ O
        out.setdefault(side, []).append(np.r_[rel[:3, 3], rel[:3, 2], (O[:3, 3] - H[:3, 3]), O[2, 2], O[:3, 0]])
for s, v in out.items():
    v = np.median(np.array(v), 0)
    print(f'hand {s}: object in hand frame {np.round(v[:3], 3)}, its z in hand frame {np.round(v[3:6], 2)}; world offset {np.round(v[6:9], 3)}, '
          f'object z.up {v[9]:+.2f}, handle (x) world {np.round(v[10:13], 2)}  [parents {fr["grasp_sim_hand"][0]}, {fr["grasp_sim_object"][0]}]')
