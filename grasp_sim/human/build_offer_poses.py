#!/usr/bin/env python3
"""2/12 (the user: "look at the bag landmarks of when I offer something, learn from them"): the user's own offering poses from the
motion library (bag skeletons, person frame: origin the pelvis on the floor, columns left / forward / up, forward = towards the robot
the user faced); stored in (right, forward, up). Kept: the hand >= 25 cm ahead of the shoulder and still (< 0.12 m/s: the object already held out), the wrist within
its ranges. Stored per side: the palm centre in the person frame and the hand's rotation in grasp_sim's hand frame
(x fingers, z palm normal; the right thumb at -y, the left hand mirrored: thumb at +y), from skeleton_fit's palm frame
(x little finger -> index, y fingers, z = x cross y; palm normal z right, -z left)."""
import glob
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import motion_library as ML  # noqa: E402

J = ML.J
out = {s: dict(palm=[], R=[], clip=[]) for s in 'lr'}
for f in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'motions', '*.npz'))):
    z = np.load(f, allow_pickle=True)
    seg = z['seg']
    L = z['L'] * np.array([-1.0, 1.0, 1.0])   # (left, forward, up) -> (right, forward, up)
    for s in 'lr':
        sh, wr = L[:, J[f'sh_{s}']], L[:, J[f'wr_{s}']]
        # the library's person frame is (left, forward, up), a mirrored frame: to (right, forward, up), a rotation frame, flip x
        M = np.diag([-1.0, 1.0, 1.0])
        Rl = np.einsum('ij,njk->nik', M, z[f'palm_R_{s}'])
        xp, yp, zp = Rl[:, :, 0], Rl[:, :, 1], Rl[:, :, 2]
        R = np.stack([yp, -xp, zp], -1) if s == 'r' else np.stack([yp, xp, -zp], -1)
        v = np.r_[np.inf, np.linalg.norm(np.diff(wr, axis=0), axis=1) * 15.0]
        v[np.r_[True, np.diff(seg) != 0]] = np.inf
        ahead = (wr - sh)[:, 1]
        keep = (ahead > 0.25) & (v < 0.12) & (np.abs(np.linalg.det(R) - 1.0) < 0.05)
        for k in np.flatnonzero(keep):
            out[s]['palm'].append(wr[k] + R[k] @ np.array([0.07, 0.0, 0.0]))
            out[s]['R'].append(R[k])
            out[s]['clip'].append(os.path.basename(f)[:-4])
np.savez_compressed(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'offer_poses.npz'),
                    **{f'{k}_{s}': np.asarray(v[k]) for s, v in out.items() for k in ('palm', 'R', 'clip')})
for s in 'lr':
    P, R = np.asarray(out[s]['palm']), np.asarray(out[s]['R'])
    n = R[:, :, 2]
    print(s, len(P), 'palm (right, fwd, up) median', np.round(np.median(P, 0), 2),
          '| palm normal up', f"{np.mean(n[:, 2] > 0.6) * 100:.0f}%", 'side', f"{np.mean(np.abs(n[:, 2]) <= 0.6) * 100:.0f}%",
          'down', f"{np.mean(n[:, 2] < -0.6) * 100:.0f}%", '| fingers fwd', f"{np.median(R[:, 1, 0]):.2f}",
          '| palm normal toward robot (fwd)', f"{np.median(n[:, 1]):.2f}")
