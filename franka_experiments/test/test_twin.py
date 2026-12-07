"""FR3 twin (franka_experiments/twin): rt_torque_controller's law in Python and the simulated arm behind it.

The law cases mirror rt_torque_controller.cpp update() on its on_init() defaults; the arm cases check the
libfranka terms the twin adds (limitRate, one-cycle delay, rated torques, joint_velocity_violation reflex)
and that, with the feedforward of the same model (what qddot_to_torque sends), the arm follows q̈.
"""

import numpy as np
import pytest

from franka_experiments.twin.torque_law import DEFAULTS, RtTorqueLaw

DT = 0.001
HOME = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])
Z = np.zeros(7)
KP, KD = np.array(DEFAULTS['p_gains']), np.array(DEFAULTS['d_gains'])


def test_feed_forward_passes_through_at_rest():
    law = RtTorqueLaw()
    law.reset(HOME, Z)
    ff = np.array([10.0, -5.0, 2.0, 0.5, -0.3, 0.1, 0.05])
    np.testing.assert_allclose(law.step(HOME, Z, ff, True, Z, True, DT), ff, atol=1e-12)


def test_stale_feed_forward_holds_the_pose_captured_on_the_edge():
    law = RtTorqueLaw()
    law.reset(HOME, Z)
    law.step(HOME, Z, np.full(7, 5.0), False, Z, False, DT)
    assert law.holding
    q, dq = HOME.copy(), Z.copy()
    q[0] += 0.01
    dq[0] = 0.1
    tau = law.step(q, dq, np.full(7, 5.0), False, Z, False, DT)
    assert tau[0] == pytest.approx(-KP[0] * 0.01 - KD[0] * 0.1)
    assert abs(tau[1]) < 1e-12
    law.step(q, dq, Z, True, Z, True, DT)
    assert not law.holding


def test_stale_accel_realigns_the_references_and_passes_the_feed_forward():
    law = RtTorqueLaw()
    law.reset(HOME, Z)
    dq = np.full(7, 0.2)
    ff = np.full(7, 1.0)
    tau = law.step(HOME, dq, ff, True, np.full(7, 50.0), False, DT)
    np.testing.assert_allclose(tau, law.ff_scale(ff, HOME, dq) * ff)
    np.testing.assert_allclose(law.qdot_des, dq)


def test_the_envelope_is_the_firmware_curve_with_its_offset():
    """libfranka's curve: −v_offset + √(2·decel·(q_ref_hi − q)), not franka_description's limits."""
    law = RtTorqueLaw()
    q = HOME.copy()
    q[1] = DEFAULTS['velocity_q_ref_upper'][1] - 0.05
    expected = 0.95 * min(2.62, -0.20 + np.sqrt(2 * 2.585 * 0.05))
    assert law.ceiling(q)[1] == pytest.approx(expected)
    q[1] = DEFAULTS['velocity_q_ref_upper'][1] - 0.005         # inside the offset: no velocity left
    assert law.ceiling(q)[1] == 0.0


def test_velocity_reference_stops_at_the_envelope():
    law = RtTorqueLaw()
    q = HOME.copy()
    q[1] = DEFAULTS['velocity_q_ref_upper'][1] - 0.1
    law.reset(q, Z)
    qdd = Z.copy()
    qdd[1] = 500.0
    for _ in range(50):
        law.step(q, Z, Z, True, qdd, True, DT)
    assert law.qdot_des[1] == pytest.approx(law.ceiling(q)[1])


def test_feed_forward_fades_only_towards_the_envelope():
    law = RtTorqueLaw()
    top = law.ceiling(HOME)[0]
    assert law.ff_scale(np.full(7, 1.0), HOME, np.full(7, top))[0] == 0.0
    assert law.ff_scale(np.full(7, -1.0), HOME, np.full(7, top))[0] == 1.0
    assert law.ff_scale(np.full(7, 1.0), HOME, np.full(7, top - 0.125))[0] == pytest.approx(0.5)


# ── The arm ──────────────────────────────────────────────────────────────────────────────

pin = pytest.importorskip('pinocchio')


@pytest.fixture(scope='module')
def urdf():
    from franka_experiments.utils.kinematics import generate_urdf_from_xacro
    try:
        return generate_urdf_from_xacro()
    except Exception as exc:   # noqa: BLE001 - no franka_description / xacro here
        pytest.skip(f'FR3 URDF not available: {exc}')


def _twin(urdf, **kw):
    from franka_experiments.twin.arm import FR3Twin, arm_model
    kw.setdefault('joint_noise', False)
    law = kw.pop('law', None) or RtTorqueLaw()
    return FR3Twin(arm_model(urdf, kw.pop('mass_scale', 1.0)), law, q0=kw.pop('q0', HOME), **kw)


def test_the_model_is_the_seven_arm_joints_with_the_hand_and_no_gravity(urdf):
    from franka_experiments.twin.arm import ARM_JOINTS, ARMATURE, arm_model
    assert _twin(urdf).armature.tolist() == ARMATURE.tolist()           # the motors, by default
    model = arm_model(urdf)
    assert model.nv == 7 and list(model.names)[1:] == ARM_JOINTS
    assert np.allclose(model.gravity.linear, 0.0)
    heavier = arm_model(urdf, mass_scale=1.2)
    assert sum(i.mass for i in heavier.inertias) == pytest.approx(1.2 * sum(i.mass for i in model.inertias))


@pytest.mark.parametrize('armature, tol', [(None, 0.02), ('exact', 5e-3)])
def test_with_the_model_feed_forward_the_arm_follows_the_acceleration(urdf, armature, tol):
    """What qddot_to_torque sends: τ_ff = M(q) q̈ + C(q, q̇) q̇ of the URDF (gravity off in both). With the
    motors' inertia (the default) the feedforward is short and the PD makes up for it; 'exact' = a twin
    without it and without the one-cycle delay (with neither, rt_torque_controller's Kd on joint 7's bare
    link inertia is unstable)."""
    if armature == 'exact':
        twin = _twin(urdf, armature=np.zeros(7), one_cycle_delay=False)
    else:
        twin = _twin(urdf)
    data = twin.model.createData()
    q_ref, v_ref = HOME.copy(), Z.copy()
    worst = 0.0
    for k in range(2000):                                   # 2 s
        t = k * DT
        qdd = 0.6 * np.sin(2 * np.pi * 0.5 * t) * np.array([1.0, 0.5, 1.0, 0.5, 1.0, 1.0, 1.0])
        q_m, v_m = twin.q.copy(), twin.v.copy()
        tau_ff = pin.rnea(twin.model, data, q_m, v_m, qdd)
        twin.step(tau_ff, True, qdd, True)
        v_ref += qdd * DT
        q_ref += v_ref * DT
        worst = max(worst, np.max(np.abs(twin.q - q_ref)))
    assert not twin.reflex
    assert worst < tol, worst


def test_libfranka_rate_limit_and_one_cycle_delay(urdf):
    twin = _twin(urdf)
    step = np.zeros(7)
    step[0] = 20.0                                          # a 20 N·m step of τ_ff
    sent = []
    for _ in range(30):
        twin.step(step, True, Z, False)
        sent.append(twin.tau_sent.copy())
        assert np.allclose(twin.tau_applied, sent[-2] if len(sent) > 1 else 0.0)
    assert sent[0][0] == pytest.approx(1.0, abs=1e-3)        # 1000 N·m/s · 1 ms
    assert np.all(np.diff([s[0] for s in sent[:15]]) <= 1.0 + 1e-9)


def test_the_torque_sent_never_exceeds_the_rated_torque(urdf):
    twin = _twin(urdf, torque_rate_limit=False)
    twin.step(np.array([200.0, 0, 0, 0, 50.0, 0, 0]), True, Z, False)
    assert twin.tau_sent[0] == 87.0 and twin.tau_sent[4] == 12.0


def test_a_joint_past_its_envelope_trips_the_reflex_and_recovery_clears_it(urdf):
    """With the controller's own ceiling off, a sustained q̈ drives joint 1 past q̇_max: the firmware stops."""
    law = RtTorqueLaw(qdot_margin=0.0, ff_fade_band=0.0)
    twin = _twin(urdf, law=law)
    data = twin.model.createData()
    qdd = np.zeros(7)
    qdd[0] = 8.0
    for _ in range(1500):
        tau_ff = pin.rnea(twin.model, data, twin.q, twin.v, qdd)
        twin.step(tau_ff, True, qdd, True)
        if twin.reflex:
            break
    assert twin.reflex.startswith('joint_velocity_violation: fr3_joint1')
    for _ in range(1500):                                   # braked, commands ignored
        twin.step(pin.rnea(twin.model, data, twin.q, twin.v, qdd), True, qdd, True)
    assert np.max(np.abs(twin.v)) < 1e-2
    assert np.allclose(twin.tau_sent, 0.0)
    twin.error_recovery()
    assert twin.reflex == ''


def test_the_default_controller_keeps_the_arm_inside_the_envelope(urdf):
    """The same push with rt_torque_controller's ceiling and fade on: no reflex (the backstop works)."""
    twin = _twin(urdf)
    data = twin.model.createData()
    qdd = np.zeros(7)
    qdd[0] = 8.0
    for _ in range(3000):
        twin.step(pin.rnea(twin.model, data, twin.q, twin.v, qdd), True, qdd, True)
    assert twin.reflex == '', twin.reflex
    assert abs(twin.v[0]) <= 2.62


def test_joint_noise_has_the_measured_size(urdf):
    from franka_experiments.twin.arm import JS_DQ_STD, JS_Q_STD
    twin = _twin(urdf, joint_noise=True)
    q, v = np.array([twin.measure() for _ in range(4000)]).transpose(1, 0, 2)
    np.testing.assert_allclose(q.std(axis=0), JS_Q_STD, rtol=0.1)
    np.testing.assert_allclose(v.std(axis=0), JS_DQ_STD, rtol=0.1)
