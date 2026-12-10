#!/usr/bin/env python3
"""10/12/2026: the published grasps (/handover/grasp_pose, Franka TCP: z approach, y closing) in the held cup's frame, per offering hand:
radial alignment of the closing axis (1 = across the wall), distance from the cup's axis, height over its centre, score.
python3 grasp_vs_cup.py <bag>"""
import sys, json, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/grasp_sim/offer', '/handover/grasp_pose']))
obj, side, out = None, None, {}
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp]))
    if tp.endswith('offer'): side = json.loads(m.data).get('side'); continue
    if tp == '/tf':
        for x in m.transforms:
            if x.child_frame_id == 'grasp_sim_object':
                q, p = x.transform.rotation, x.transform.translation
                obj = (np.array([p.x, p.y, p.z]), Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix())
        continue
    if obj is None or side is None: continue
    p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z]); q = m.pose.orientation
    R = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    pl = obj[1].T @ (p - obj[0]); cl = obj[1].T @ R[:, 1]; ap = obj[1].T @ R[:, 2]
    rr = np.hypot(pl[0], pl[1]); rad = abs(cl[:2] @ pl[:2]) / max(rr * np.linalg.norm(cl[:2]), 1e-9)
    if rr > 0.15: continue
    out.setdefault(side, []).append([rad, rr, pl[2], -ap[2], m.score, np.degrees(np.arctan2(pl[1], pl[0]))])
for s, v in out.items():
    v = np.array(v)
    print(f'hand {s}: {len(v)} grasps | closing . radial p10/p50 {np.percentile(v[:, 0], 10):.2f}/{np.median(v[:, 0]):.2f}; r from the axis p50 '
          f'{100 * np.median(v[:, 1]):.1f} cm; height over the centre p50 {100 * np.median(v[:, 2]):.1f} cm; approach down p50 {np.median(v[:, 3]):.2f}; '
          f'score p50 radial>0.9 {np.median(v[v[:, 0] > 0.9, 4]):.2f} vs <0.8 {np.median(v[v[:, 0] < 0.8, 4]) if (v[:, 0] < 0.8).any() else float("nan"):.2f}; azimuth from the handle p50 {np.median(np.abs(v[:, 5])):.0f} deg; share radial>0.9 {np.mean(v[:, 0] > 0.9):.2f}')
