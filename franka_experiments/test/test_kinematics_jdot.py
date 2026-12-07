"""J̇q̇ of the point and TCP Jacobians against finite differences of the velocity, on the FR3 model.

Before this fix CBFKinematics.point_jacobian missed ω × ṗ (pinocchio's LOCAL_WORLD_ALIGNED J̇ has
the spatial, not the classical, linear acceleration, and r = p − o rotates with the link), and the
commanders' TCP J̇ missed ω × v_tcp: J̇q̇ was off by about its own size at 1 rad/s per joint. Found
on the KUKA iisy port of this package (kuka-thales, 13/11/2026), same code.
"""

import numpy as np
import pytest

pin = pytest.importorskip('pinocchio')

from franka_experiments.utils.kinematics import (  # noqa: E402
    CBFKinematics, classical_jdot, generate_urdf_from_xacro)

FRAMES = ('fr3_link3', 'fr3_link4', 'fr3_link5', 'fr3_link6', 'fr3_link7', 'fr3_hand_tcp')


@pytest.fixture(scope='module')
def model():
    try:
        urdf = generate_urdf_from_xacro()
    except Exception as exc:   # noqa: BLE001 - no franka_description / xacro in this environment
        pytest.skip(f'FR3 URDF not available: {exc}')
    return pin.buildModelFromXML(urdf)


def _random_state(model, rng):
    q = pin.randomConfiguration(model, 0.7 * model.lowerPositionLimit, 0.7 * model.upperPositionLimit)
    return q, rng.uniform(-1.0, 1.0, model.nv)


def _point_velocity(kin, q, v, fid, r_local):
    kin.update(q, v, with_jdot=False)
    M = kin.data.oMf[fid]
    return kin.point_jacobian_pos(fid, M.translation + M.rotation @ r_local) @ v


def _fd(f, model, q, v, h=1e-6):
    """d/dt f(q) along q̇ = v at q̈ = 0 (central difference)."""
    return (f(pin.integrate(model, q, v * h)) - f(pin.integrate(model, q, -v * h))) / (2 * h)


def test_point_jacobian_jdot_matches_finite_differences(model):
    kin, rng = CBFKinematics(model), np.random.default_rng(0)
    worst = 0.0
    for _ in range(40):
        q, v = _random_state(model, rng)
        for name in FRAMES:
            fid = model.getFrameId(name)
            r_local = rng.uniform(-0.15, 0.15, 3)       # a point fixed on the link (a capsule point)
            kin.update(q, v, with_jdot=True)
            M = kin.data.oMf[fid]
            _, Jpd = kin.point_jacobian(fid, M.translation + M.rotation @ r_local)
            truth = _fd(lambda qq: _point_velocity(kin, qq, v, fid, r_local), model, q, v)
            worst = max(worst, np.linalg.norm(Jpd @ v - truth))
    assert worst < 1e-5, worst


def test_classical_jdot_of_the_tcp(model):
    """J̇q̇ of the TCP frame Jacobian (the commanders' task-space feedforward), linear and angular."""
    data, rng = model.createData(), np.random.default_rng(1)
    fid = model.getFrameId('fr3_hand_tcp')

    def J(q):
        pin.computeJointJacobians(model, data, q)
        pin.updateFramePlacements(model, data)
        return pin.getFrameJacobian(model, data, fid, pin.LOCAL_WORLD_ALIGNED).copy()

    for _ in range(40):
        q, v = _random_state(model, rng)
        truth = _fd(lambda qq: J(qq) @ v, model, q, v)
        pin.computeJointJacobiansTimeVariation(model, data, q, v)
        pin.updateFramePlacements(model, data)
        J6 = pin.getFrameJacobian(model, data, fid, pin.LOCAL_WORLD_ALIGNED)
        dJ = classical_jdot(J6, pin.getFrameJacobianTimeVariation(
            model, data, fid, pin.LOCAL_WORLD_ALIGNED), v)
        assert np.linalg.norm(dJ @ v - truth) < 1e-5
