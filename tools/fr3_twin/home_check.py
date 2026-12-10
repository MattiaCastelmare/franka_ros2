#!/usr/bin/env python3
"""10/12/2026: the real TCP (tf fr3_hand_tcp) in each HOME phase of a twin bag against the TCP at the start of the run: is the arm
really back at its initial pose?  python3 home_check.py <bag>"""
import sys, rosbag2_py, numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot
try:
    r = rosbag2_py.SequentialCompressionReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
except ValueError:   # a plain bag (10/12: the light bags of the parallel twins)
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id=''), rosbag2_py.ConverterOptions('', ''))
T = {t.name: t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/tf_static', '/handover/grasp_phase']))
fr, ph, pt, start, rows = {}, None, None, None, []
def M(tr):
    q, p = tr.rotation, tr.translation; A = np.eye(4); A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); A[:3, 3] = [p.x, p.y, p.z]; return A
def chain(n):
    A = np.eye(4)
    for _ in range(20):
        if n not in fr: return A
        p, X = fr[n]; A = X @ A; n = p
    return A
while r.has_next():
    tp, d, ts = r.read_next(); m = deserialize_message(d, get_message(T[tp])); t = ts * 1e-9
    if tp.endswith('phase'):
        new = m.data.split('|')[0]
        if ph == 'HOME' and pt is not None and rows and rows[-1][0] == pt:
            pass
        ph, pt = new, t; continue
    for x in m.transforms: fr[x.child_frame_id] = (x.header.frame_id, M(x.transform))
    if 'fr3_hand_tcp' not in fr or 'fr3_link7' not in fr: continue
    A = chain('fr3_hand_tcp')
    if start is None and 'fr3_link7' in fr:
        start = A.copy(); continue
    if ph == 'HOME' and start is not None:
        dp = np.linalg.norm(A[:3, 3] - start[:3, 3]); da = np.degrees(Rot.from_matrix(start[:3, :3].T @ A[:3, :3]).magnitude())
        rows.append((pt, t - pt, dp, da))
print('rows', len(rows), 'start', None if start is None else np.round(start[:3, 3], 3), 'frames', list(fr)[:8])
import collections
g = collections.OrderedDict()
for pt_, dt, dp, da in rows: g.setdefault(pt_, []).append((dt, dp, da))
for k, v in g.items():
    v = np.array(v); best = v[np.argmin(v[:, 1])]
    print(f'HOME at {k:.1f}: lasted {v[-1, 0]:.1f} s, TCP from the start: at entry {100 * v[0, 1]:.1f} cm {v[0, 2]:.0f} deg, at exit {100 * v[-1, 1]:.1f} cm {v[-1, 2]:.0f} deg, closest {100 * best[1]:.1f} cm')
