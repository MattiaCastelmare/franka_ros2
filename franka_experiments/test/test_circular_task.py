"""task:=circular: the circle of config/circular.yaml is reachable on the FR3.

IK along the circle with the TCP held as at q_home (orientation_mode fixed, the default): every joint
stays inside the CBF's ranges (franka_description inside the firmware's velocity envelope) with a
margin. The least-tilt profile (orientation_mode min_tilt, from kuka-thales) needs no tilt there and
its rate matches the rotation it describes.
"""

import os

import numpy as np
import pytest
import yaml

pin = pytest.importorskip('pinocchio')

from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_LOWER, FR3_VEL_Q_REF_UPPER  # noqa: E402

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
Q_HOME = np.array([0.0, -0.7854, 0.0, -2.3562, 0.0, 1.5708, 0.7854])


def _params():
    with open(os.path.join(CONFIG, 'circular.yaml')) as f:
        return yaml.safe_load(f)['pentagon_qddot_commander']['ros__parameters']


def _circle():
    p = _params()
    assert p['path_type'] == 'circle' and p['plane'] == 'yz'
    return np.array(p['center_xyz'], dtype=float), float(p['radius'])


def _model():
    from franka_experiments.utils.kinematics import (
        generate_urdf_from_xacro, resolve_arm_joint_ids, resolve_frame_id)
    model = pin.buildModelFromXML(generate_urdf_from_xacro())
    ids = resolve_arm_joint_ids(model)
    return model, resolve_frame_id(model, 'fr3_hand_tcp'), [model.joints[i].idx_q for i in ids]


def _ranges():
    from franka_experiments.utils.config import load_franka_joint_limits
    jl = load_franka_joint_limits([f'joint{i}' for i in range(1, 8)])
    return np.maximum(jl['q_min'], FR3_VEL_Q_REF_LOWER), np.minimum(jl['q_max'], FR3_VEL_Q_REF_UPPER)


def _profile(center, radius, margin_deg=15.0, n=24):
    from franka_experiments.utils.orientation_profile import min_tilt_profile
    model, tcp, idx = _model()
    data = model.createData()
    qf = pin.neutral(model)
    qf[idx] = Q_HOME
    pin.framesForwardKinematics(model, data, qf)
    R0 = data.oMf[tcp].rotation.copy()
    lo, hi = _ranges()
    m = np.radians(margin_deg)
    path = lambda phi: center + radius * np.array([0.0, np.cos(2 * np.pi * phi), np.sin(2 * np.pi * phi)])
    prof, info = min_tilt_profile(model, tcp, idx, Q_HOME, R0, path, lo + m, hi - m, n=n)
    return prof, info, (lo, hi, m), R0


def test_the_circle_is_reachable_with_the_tool_down_inside_the_cbf_ranges():
    center, radius = _circle()
    assert _params()['orientation_mode'] == 'fixed'
    prof, info, (lo, hi, m), _ = _profile(center, radius)
    assert info['ok'], info['max_pos_err']
    assert info['max_tilt_deg'] < 1.0          # fixed orientation is enough: min_tilt would not tilt
    assert np.all(info['q_path'] >= lo + m - 1e-6) and np.all(info['q_path'] <= hi - m + 1e-6)
    assert center[2] - radius >= 0.15          # the gripper stays well above the table


def test_profile_rate_matches_the_rotation_it_describes():
    center, radius = _circle()
    prof, info, _, R0 = _profile(center, radius, n=24)
    phi, phid, h = 0.3, 1.0 / 6.0, 1e-4
    R, w, _ = prof.reference(phi, phid, 0.0)
    R2 = prof.rotation(phi + h * phid)
    w_num = pin.log3(R2 @ R.T) / h
    assert np.allclose(w, w_num, atol=1e-3)
    # periodic: the seam is continuous
    assert np.allclose(prof.rotation(0.0), prof.rotation(1.0 - 1e-9), atol=1e-6)
