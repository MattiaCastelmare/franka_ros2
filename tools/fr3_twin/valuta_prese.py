#!/usr/bin/env python3
"""10/12/2026 evening: scores the grasps a replayed grasp node published (prova_prese.sh) against the twin bag's truth.
For each GRIP window of the original bag (at each GRIP of /handover/grasp_phase) the last grasp published:
  centre  = its TCP offset from the held object's centre, perpendicular to the fingers, / the object's half size (dims of scene.py)
            (twin 10/12: failures 0.93-1.0, held grasps 0.73);
  hand    = the open fingers' distance from the D455 skeleton (/handover/hand_tracking_raw) [cm] (contact < 0.5);
  reach   = the wrist (21 cm back along the approach) from the FR3 shoulder [cm].
python3 valuta_prese.py <original bag> <replayed grasps bag>"""
import sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation as Rot

DIMS = {'cube': (5, 5, 5), 'box': (6, 3.5, 11), 'can': (6.6, 6.6, 12), 'bottle': (6, 6, 20), 'mouse': (6, 11, 3.5),
        'ball': (6.5, 6.5, 6.5), 'cup': (8, 8, 9.5), 'watch': (4, 4, 1.2), 'pen': (1, 1, 14), 'screwdriver': (2.5, 2.5, 20),
        'hammer': (3, 3, 30)}


def reader(uri, topics):
    try:
        r = rosbag2_py.SequentialCompressionReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except (ValueError, RuntimeError):
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    T = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in T]))
    while r.has_next():
        tp, data, t = r.read_next()
        yield tp, deserialize_message(data, get_message(T[tp])), t * 1e-9


def M(tr):
    q, p = tr.rotation, tr.translation
    A = np.eye(4)
    A[:3, :3] = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    A[:3, 3] = [p.x, p.y, p.z]
    return A


def main():
    orig, rep = sys.argv[1], sys.argv[2]
    tf, obj_T, closes, skel, held = {}, [], [], [], []
    phase = ''
    for tp, m, t in reader(orig, ['/tf', '/tf_static', '/handover/grasp_phase', '/handover/hand_tracking_raw', '/grasp_sim/held']):
        if tp in ('/tf', '/tf_static'):
            for x in m.transforms:
                tf[x.child_frame_id] = (x.header.frame_id, M(x.transform))
            if 'grasp_sim_object' in tf:
                A, n = np.eye(4), 'grasp_sim_object'
                for _ in range(10):
                    if n not in tf:
                        break
                    par, B = tf[n]
                    A = B @ A
                    n = par
                    if n in ('base', 'fr3_link0', 'world'):
                        break
                obj_T.append((t, A))
        elif tp == '/handover/grasp_phase':
            ph = m.data.split('|')[0] if m.data else ''
            if ph == 'GRIP' and phase != 'GRIP':
                closes.append(t)
            phase = ph
        elif tp == '/handover/hand_tracking_raw':
            if len(m.hand_points) == 21:
                kp = np.array([[p.x, p.y, p.z] for p in m.hand_points], float)
                skel.append((t, kp[np.isfinite(kp).all(1)]))
        elif tp == '/grasp_sim/held':
            held.append((t, m.data))
    grasps = [(t, m) for tp, m, t in reader(rep, ['/handover/grasp_pose'])]
    if not grasps:
        print('no grasps published by the replayed node'); return
    gt = np.array([g[0] for g in grasps])
    ot = np.array([o[0] for o in obj_T]) if obj_T else np.zeros(0)
    st = np.array([s[0] for s in skel]) if skel else np.zeros(0)
    rows = []
    for tc in closes:
        k = np.searchsorted(gt, tc) - 1
        if k < 0 or tc - gt[k] > 3.0:
            rows.append(('?', None, None, None)); continue
        g = grasps[k][1]
        p = np.array([g.pose.position.x, g.pose.position.y, g.pose.position.z])
        q = g.pose.orientation
        R = Rot.from_quat([q.x, q.y, q.z, q.w]).as_matrix()       # TCP: z approach, y closing
        name = next((h for th, h in reversed(held) if th <= tc and h), '?')
        cen = hd = None
        if len(ot):
            Ao = obj_T[max(0, np.searchsorted(ot, tc) - 1)][1]
            c = 100 * (Ao[:3, :3].T @ (p - Ao[:3, 3]))
            fa = np.abs(Ao[:3, :3].T @ R[:, 1])
            fi = int(np.argmax(fa))
            if name in DIMS:
                h = np.array(DIMS[name]) / 2.0
                cen = max(abs(c[i]) / h[i] for i in range(3) if i != fi)
        if len(st):
            kp = skel[max(0, np.searchsorted(st, tc) - 1)][1]
            if len(kp):
                F = np.array([p + sd * 0.04 * R[:, 1] - f * 0.037 * R[:, 2] for sd in (-1, 1) for f in (0, 0.5, 1)])
                hd = 100 * float(np.linalg.norm(F[:, None] - kp[None], axis=2).min()) - 1.0   # finger skin ~1 cm
        reach = 100 * float(np.linalg.norm(p - 0.21 * R[:, 2] - np.array([0, 0, 0.333])))
        rows.append((name, cen, hd, reach))
    print(f'{"object":12s} {"centre/half":>11s} {"hand cm":>8s} {"wrist reach cm":>15s}')
    for n, c, h, r in rows:
        print(f'{n:12s} {"-" if c is None else f"{c:.2f}":>11s} {"-" if h is None else f"{h:.1f}":>8s} {"-" if r is None else f"{r:.0f}":>15s}')
    C = [c for _, c, _, _ in rows if c is not None]
    H = [h for _, _, h, _ in rows if h is not None]
    if C:
        print(f'SUMMARY grips {len(rows)}: centre median {np.median(C):.2f}, on the edge (>0.9) {100 * np.mean(np.array(C) > 0.9):.0f} %'
              + (f'; fingers < 0.5 cm from the skeleton {100 * np.mean(np.array(H) < 0.5):.0f} %, median {np.median(H):.1f} cm' if H else ''))


if __name__ == '__main__':
    main()
