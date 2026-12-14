#!/usr/bin/env python3
"""D455 hand-eye from the TAG POSITIONS only (30/11/2026, the user: "without moving joints 5 and 6").

calib_d455.sh with joints 5-6 still and the tag 1.7-1.9 m from the D455: the classic hand-eye (Tsai / Park / Daniilidis) solves from
the tag's ROTATIONS, a few degrees off at that distance, and with only joints 1-4 turning the tag it is ill-conditioned: 125 mm error,
the methods 3-19 cm apart (dataset 20261130_121841). The tag's POSITION is good at that distance: here the camera pose (6) and the
tag's point on the flange (3) are fitted together by robust least squares on  R_bc p_cam_i + t_bc = T_base_flange_i p_tag,
started from the calibration in use. Fit on half the poses, tested on the other half, then on all.
  python3 handeye_positions.py <experiment_logs/handeye/handeye_*.yaml>            report only
  python3 handeye_positions.py <dataset.yaml> --apply                               and write camera_extrinsics.yaml if the test < 10 mm
HOST or container (numpy, scipy, pyyaml)."""
import os
import shutil
import sys

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
EXT = os.path.join(HERE, '..', '..', 'franka_thales_experiments', 'config', 'camera_extrinsics.yaml')
MAX_TEST_MM = 10.0


def main():
    d = yaml.safe_load(open(sys.argv[1]))
    Tbe = [np.array(s['T_base_ee']) for s in d['samples']]
    pc = [np.array(s['T_cam_tag'])[:3, 3] for s in d['samples']]
    e = yaml.safe_load(open(EXT))
    R0 = Rotation.from_quat([e['rotation'][k] for k in 'xyzw'])
    t0 = np.array([e['translation'][k] for k in 'xyz'])

    def resid(x, idx):
        R = Rotation.from_rotvec(x[:3])
        return np.concatenate([R.apply(pc[i]) + x[3:6] - (Tbe[i][:3, :3] @ x[6:9] + Tbe[i][:3, 3]) for i in idx])

    def fit(idx):
        return least_squares(resid, np.r_[R0.as_rotvec(), t0, 0.0, 0.0, 0.05], args=(idx,), loss='soft_l1', f_scale=0.01).x

    n = len(Tbe)
    idx = np.arange(n)
    J = np.array([s['joints'] for s in d['samples']])
    print(f'{n} poses; joint ranges used [rad]: {np.ptp(J, 0).round(2).tolist()}; tag {np.linalg.norm(pc, axis=1).min():.2f}-'
          f'{np.linalg.norm(pc, axis=1).max():.2f} m from the camera')
    tests = []
    for a, b in ((idx[::2], idx[1::2]), (idx[1::2], idx[::2])):
        tests.append(np.linalg.norm(resid(fit(a), b).reshape(-1, 3), axis=1))
    test = np.concatenate(tests)
    x = fit(idx)
    E = np.linalg.norm(resid(x, idx).reshape(-1, 3), axis=1)
    old = np.linalg.norm(resid(np.r_[R0.as_rotvec(), t0, x[6:9]], idx).reshape(-1, 3), axis=1)
    R = Rotation.from_rotvec(x[:3])
    print(f'test (fit on half, checked on the other half): mean {1000 * test.mean():.1f} mm, p90 {1000 * np.percentile(test, 90):.1f}, '
          f'max {1000 * test.max():.1f} mm')
    print(f'all poses: mean {1000 * E.mean():.1f} mm; the calibration in use on them: {1000 * old.mean():.1f} mm')
    print(f'new camera t {x[3:6].round(4).tolist()}, change vs in use {100 * np.linalg.norm(x[3:6] - t0):.1f} cm / '
          f'{np.degrees((R * R0.inv()).magnitude()):.1f} deg; tag on the flange {x[6:9].round(3).tolist()} m')
    ok = test.mean() * 1000 < MAX_TEST_MM
    if '--apply' not in sys.argv:
        print('report only (--apply writes it)' + ('' if ok else f': and it would NOT be written, test over {MAX_TEST_MM:.0f} mm'))
        return
    if not ok:
        print(f'NOT written: test {1000 * test.mean():.1f} mm > {MAX_TEST_MM:.0f} mm (more poses, wider joints 1-4, the tag nearer the D455)')
        sys.exit(1)
    shutil.copy(EXT, EXT + '.bak')
    q = R.as_quat()
    open(EXT, 'w').write(f"""# D455 from the tag positions ({os.path.basename(sys.argv[1])}, scripts/calib/handeye_positions.py): test {1000 * test.mean():.1f} mm
parent_frame: base
child_frame: camera_color_optical_frame
translation:
  x: {x[3]:.6f}
  y: {x[4]:.6f}
  z: {x[5]:.6f}
rotation:
  x: {q[0]:.6f}
  y: {q[1]:.6f}
  z: {q[2]:.6f}
  w: {q[3]:.6f}
""")
    print(f'written {os.path.normpath(EXT)} (the old one: .bak)')


if __name__ == '__main__':
    main()
