#!/usr/bin/env python3
"""10/12/2026: how much the palm estimate moves while the robot descends (the hand ~still): the follow node's palm speed (HandState
palm_velocity, the same signal grasp_abort_speed_m_s 0.25 reads) and the palm drift from the start of the descent (grasp_abort_move_m 0.05).
Same numbers for a lab bag (kuka-thales) and a twin bag (franka_ros2).  python3 palm_noise.py <bag dir> [<bag dir> ...]"""
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
for bag in sys.argv[1:]:
    try:
        r = rosbag2_py.SequentialCompressionReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except ValueError:   # an uncompressed bag (lab)
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = ['/handover/hand_state', '/handover/grasp_phase']
    r.set_filter(rosbag2_py.StorageFilter(topics=[w for w in want if w in types]))
    H, P = [], []
    while r.has_next():
        tp, data, ts = r.read_next()
        try:
            m = deserialize_message(data, get_message(types[tp]))
        except Exception:
            bad = globals().get('bad', 0) + 1; globals()['bad'] = bad
            continue
        if tp == '/handover/grasp_phase':
            P.append((ts * 1e-9, m.data.split('|')[0]))
        elif m.position_valid:
            v = m.palm_velocity; p = m.palm_position
            H.append((ts * 1e-9, p.x, p.y, p.z, np.linalg.norm([v.x, v.y, v.z]) if m.velocity_valid else np.nan))
    H = np.array(H); sp, dr, n = [], [], 0
    for i, (t, ph) in enumerate(P):
        if ph != 'DESCEND':
            continue
        t1 = P[i + 1][0] if i + 1 < len(P) else t + 3
        w = H[(H[:, 0] >= t) & (H[:, 0] < t1)]
        if len(w) < 3:
            continue
        n += 1; sp += list(w[:, 4][np.isfinite(w[:, 4])]); dr.append(np.max(np.linalg.norm(w[:, 1:3] - w[0, 1:3], axis=1)))
    sp = np.array(sp); dr = np.array(dr)
    print('undecodable', globals().get('bad', 0))
    print(f'{bag.rstrip("/").split("/")[-1]}: descents {n}, palm speed p50 {np.median(sp):.3f} p90 {np.percentile(sp, 90):.3f} m/s, '
          f'> 0.25 m/s in {100 * np.mean(sp > 0.25):.1f} % of samples; palm drift in the descent p50 {100 * np.median(dr):.1f} max {100 * dr.max():.1f} cm, '
          f'descents with drift > 5 cm {int((dr > 0.05).sum())}')
