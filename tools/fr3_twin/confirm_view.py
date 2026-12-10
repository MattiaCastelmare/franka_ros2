#!/usr/bin/env python3
"""10/12/2026: in each CONFIRM of a twin bag, where the held object is in the D405 image (pixel of its centre, depth) and the D405's
'held' count: does the gripper camera frame the object?  python3 confirm_view.py <twin bag dir>"""
import sys, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
def reader(uri):
    try:
        r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except Exception:
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    return r
r = reader(sys.argv[1])
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/handover/grasp_phase', '/handover/d405_hold', '/d405/d405/color/camera_info', '/grasp_sim/offer']))
frames, static, P, H, K, OF = {}, {}, [], [], None, []
def tm(tr):
    q, p = tr.rotation, tr.translation
    M = np.eye(4); M[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); M[:3, 3] = [p.x, p.y, p.z]; return M
samples = []
last_t = -1
while r.has_next():
    tp, d, ts = r.read_next(); t = ts * 1e-9; m = deserialize_message(d, get_message(T[tp]))
    if tp == '/tf_static':
        for x in m.transforms: static[x.child_frame_id] = (x.header.frame_id, tm(x.transform))
    elif tp == '/tf':
        for x in m.transforms: frames[x.child_frame_id] = (x.header.frame_id, tm(x.transform))
        if t - last_t > 0.1:
            last_t = t; samples.append((t, dict(frames)))
    elif tp.endswith('grasp_phase'): P.append((t, m.data.split('|')[0]))
    elif tp.endswith('d405_hold'): H.append((t, m.data))
    elif tp.endswith('camera_info') and K is None: K = np.array(m.k).reshape(3, 3)
    elif tp.endswith('offer'):
        import json; OF.append((t, json.loads(m.data).get('side')))
X405 = np.eye(4); X405[:3, :3] = Rot.from_quat([0.00649, 0.00164, 0.39503, 0.91864]).as_matrix(); X405[:3, 3] = [-0.0484, 0.0356, 0.0734]   # d405_extrinsics.yaml
def chain(fr, name):
    M = np.eye(4); n = name
    for _ in range(30):
        e = fr.get(n) or static.get(n)
        if e is None: return M if n in ('base', 'world', 'fr3_link0') else None
        M = e[1] @ M; n = e[0]
    return M
H = np.array(H) if H else np.zeros((0, 2))
print('frames', sorted(set(list(frames) + list(static)))[:60])
for i, (t0, ph) in enumerate(P):
    if ph != 'CONFIRM': continue
    t1 = P[i + 1][0] if i + 1 < len(P) else t0 + 5
    side = [s for ts_, s in OF if ts_ <= t0]
    rows = []
    for t, fr in samples:
        if not (t0 + 0.5 <= t <= t1): continue
        L8 = chain(fr, 'fr3_link8'); O = chain(fr, 'grasp_sim_object')
        C = None if L8 is None else L8 @ X405
        if C is None or O is None: continue
        pc = np.linalg.inv(C) @ O[:, 3]
        u = K @ pc[:3] / max(pc[2], 1e-6) if K is not None else [np.nan] * 3
        rows.append((pc[2], u[0], u[1]))
    hh = H[(H[:, 0] >= t0) & (H[:, 0] <= t1), 1] if len(H) else []
    if rows:
        a = np.array(rows)
        print(f'CONFIRM {t0:.1f}-{t1:.1f} -> {P[i + 1][1] if i + 1 < len(P) else "?"}, hand {side[-1] if side else "?"}: object depth {np.median(a[:, 0]):.2f} m, '
              f'pixel u {np.median(a[:, 1]):.0f} v {np.median(a[:, 2]):.0f} (640x480), D405 frames 0/1/2/3: {[int(np.sum(np.asarray(hh) == k)) for k in range(4)]}')
    else:
        print(f'CONFIRM {t0:.1f}: no tf')
