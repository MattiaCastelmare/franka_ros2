#!/usr/bin/env python3
"""FR3 side of the run CSVs (13/11/2026): from the joint logger of the grasp_sim replay (joints, phases, the simulated palm), the same
motion.csv / segments.csv columns as the KUKA (motion_csv.py). Only the replay's own run is used (the first clock run of the record).
  python3 franka_replay_post.py <joints.npz> <out dir> <fr3 urdf>   (franka_ros2 container: pinocchio)"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import motion_csv as MC  # noqa: E402

z = np.load(sys.argv[1], allow_pickle=True)
out, urdf = sys.argv[2], sys.argv[3]
os.makedirs(out, exist_ok=True)
names = [str(n) for n in z['names']]
js, pt, ph = z['js'], z['ph_t'], np.array([str(p) for p in z['ph']])
first = lambda tt: (np.r_[np.where(np.diff(tt) < -1.0)[0], len(tt) - 1][0] + 1) if len(tt) else 0  # end of the first clock run
js = js[:first(js[:, 0])]
k = first(pt)
pt, ph = pt[:k], ph[:k]
hand = z['hand'] if 'hand' in z.files and len(z['hand']) else None
if hand is not None:
    hand = hand[:first(hand[:, 0])]
arm = [f'fr3_joint{i}' for i in range(1, 8)]
col = {n: i + 1 for i, n in enumerate(names)}
Q = js[:, [col[n] for n in arm]]
grip = None
if 'fr3_finger_joint1' in col and 'fr3_finger_joint2' in col:
    grip = np.column_stack([js[:, 0], js[:, col['fr3_finger_joint1']] + js[:, col['fr3_finger_joint2']]])  # finger opening [m]
kin = MC.Kin(urdf, 'fr3_hand_tcp', arm)
M = MC.build(js[:, 0], Q, kin, pt, ph, hand, grip)
MC.write_motion(os.path.join(out, 'motion_fr3.csv'), M, arm, 'finger_width_m')
rows = MC.segments(M, 'franka')
MC.write_segments(os.path.join(out, 'segments_fr3.csv'), rows)
open(os.path.join(out, 'summary_fr3.md'), 'w').write('\n'.join(MC.SUMMARY_HEAD + MC.summary_lines(rows, 'FR3')) + '\n')
print('\n'.join(MC.summary_lines(rows, 'FR3')))
