"""F-3-3: the phase governor's reference derivatives (experiment/cbf-reactivity).

The commander advances its timing law on a virtual clock, ``dtau = sigma * dt``.
The law returns ds/dtau and d2s/dtau2; the reference needs ds/dt = sigma * ds/dtau
and d2s/dt2 = sigma^2 * d2s/dtau2 + dsigma/dt * ds/dtau. 'original' (the shipped
default) feeds the virtual-time values to the path unscaled; GovernedPhase
('consistent') applies the chain rule on a low-passed sigma.

These tests check the reference as a SIGNAL: the finite differences of the
published p_d must match the published v_d, and those of v_d must match a_d.
"""
import os

import numpy as np
import pytest

from franka_experiments.utils.timing_law import GovernedPhase, LinearTimingLaw
from franka_experiments.utils.trajectory import CircularPath

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DT = 0.01
RATE = 1.0 / 6.0                       # path_cycle_time 6 s
CENTER, RADIUS = np.array([0.4, 0.0, 0.45]), 0.25


def _sigma_profile(n, seed=0):
    """Governor-like sigma: steps (cbf_status updates), a ramp, noise, a floor."""
    rng = np.random.default_rng(seed)
    t = np.arange(n) * DT
    sig = np.ones(n)
    sig[(t > 2.0) & (t < 3.0)] = 0.5                                  # step down/up
    ramp = (t >= 3.5) & (t < 5.0)
    sig[ramp] = 1.0 - 0.95 * (t[ramp] - 3.5) / 1.5                    # down to 0.05
    sig[(t >= 5.0) & (t < 6.0)] = 0.05                                # the floor
    noisy = (t >= 6.5) & (t < 8.0)
    held = np.repeat(rng.uniform(0.2, 0.9, size=n // 3 + 1), 3)[:n]   # 33 Hz updates
    sig[noisy] = held[noisy]
    return sig


def _run(mode, sigma, tau_s=0.1, soft_start=1.0):
    law = LinearTimingLaw(rate=RATE, soft_start_s=soft_start)
    law.reset(0.0)
    path = CircularPath(CENTER, radius=RADIUS, plane='yz')
    gp = GovernedPhase(tau_s)
    P, V, A, S = [], [], [], []
    for sig in sigma:
        if mode == 'original':
            s, s1, s2 = law.step(DT * sig)
            sd, sdd = s1, s2
        else:
            s, s1, s2, sd, sdd = gp.step(law, DT, sig)
        P.append(path.position(s).copy())
        V.append(path.velocity(s, sd).copy())
        A.append(path.acceleration(s, sd, sdd).copy())
        S.append(gp.sigma if mode != 'original' else sig)
    return np.array(P), np.array(V), np.array(A), np.array(S)


def _fd_errors(P, V, A):
    """Relative mismatch of backward differences against the published derivatives."""
    dP = np.diff(P, axis=0) / DT
    dV = np.diff(V, axis=0) / DT
    # The phase is integrated forward-Euler with the NEW rate (s_k = s_k-1 + s'_k
    # sigma_k dt) and dsigma/dt is a backward difference, so the backward
    # differences of p_d and v_d at tick k are the tick-k derivatives, up to the
    # path curvature over one tick.
    ev = np.linalg.norm(dP - V[1:], axis=1)
    ea = np.linalg.norm(dV - A[1:], axis=1)
    return ev, ea


def test_constant_sigma_one_is_identical_to_original():
    sig = np.ones(600)
    Po, Vo, Ao, _ = _run('original', sig)
    Pc, Vc, Ac, _ = _run('consistent', sig)
    np.testing.assert_allclose(Pc, Po, atol=1e-12)
    np.testing.assert_allclose(Vc, Vo, atol=1e-12)
    np.testing.assert_allclose(Ac, Ao, atol=1e-12)


def test_consistent_velocity_and_acceleration_match_the_position_signal():
    sig = _sigma_profile(900)
    P, V, A, _ = _run('consistent', sig)
    ev, ea = _fd_errors(P, V, A)
    vmax = np.max(np.linalg.norm(V, axis=1))
    amax = np.max(np.linalg.norm(A, axis=1))
    assert np.max(ev) < 0.02 * vmax, np.max(ev)
    assert np.max(ea) < 0.05 * amax, np.max(ea)


def test_original_overstates_velocity_by_one_over_sigma():
    """F-3-3 as shipped: |v_d| / |dp_d/dt| = 1 / sigma while sigma < 1."""
    sig = np.full(800, 0.5)
    sig[:150] = 1.0                                   # soft start at full speed
    P, V, A, _ = _run('original', sig)
    dP = np.linalg.norm(np.diff(P, axis=0), axis=1) / DT
    k = slice(400, 700)                               # well after the soft start
    ratio = np.linalg.norm(V[1:], axis=1)[k] / dP[k]
    np.testing.assert_allclose(ratio, 2.0, rtol=0.01)
    # and the centripetal acceleration by 1/sigma^2
    a_true = (2 * np.pi * RATE * 0.5) ** 2 * RADIUS
    np.testing.assert_allclose(np.linalg.norm(A, axis=1)[400:700], 4.0 * a_true, rtol=0.01)


def test_consistent_scales_velocity_and_centripetal_acceleration():
    sig = np.full(1200, 0.5)
    sig[:150] = 1.0
    P, V, A, S = _run('consistent', sig)
    k = slice(700, 1100)                              # sigma filter settled
    v_true = 2 * np.pi * RADIUS * RATE * 0.5
    np.testing.assert_allclose(np.linalg.norm(V, axis=1)[k], v_true, rtol=1e-3)
    np.testing.assert_allclose(np.linalg.norm(A, axis=1)[k], v_true ** 2 / RADIUS, rtol=1e-3)


def test_sigma_dot_term_carries_the_tangential_deceleration():
    """A sigma step 1 -> 0.05 decelerates the reference along the path: a_d must
    have a tangential component opposite to v_d while sigma falls."""
    sig = np.ones(600)
    sig[300:] = 0.05
    P, V, A, S = _run('consistent', sig, soft_start=0.5)
    k = 305
    t_hat = V[k] / np.linalg.norm(V[k])
    assert np.dot(A[k], t_hat) < -0.1


def test_sigma_dot_is_bounded_by_the_filter():
    gp = GovernedPhase(0.1)
    law = LinearTimingLaw(rate=RATE, soft_start_s=0.0)
    law.reset(0.0)
    worst = 0.0
    for sig in [1.0] * 10 + [0.05] * 100 + [1.0] * 100:
        gp.step(law, DT, sig)
        worst = max(worst, abs(gp.sigma_dot))
    assert worst <= (1.0 - 0.05) / (0.1 + DT) + 1e-9


def test_phase_still_progresses_at_the_floor():
    law = LinearTimingLaw(rate=RATE, soft_start_s=0.0)
    law.reset(0.0)
    gp = GovernedPhase(0.1)
    for _ in range(1000):
        s, *_ = gp.step(law, DT, 0.05)
    assert s > 0.05 * RATE * 10.0 * 0.9


def test_reset_restores_full_speed():
    gp = GovernedPhase(0.1)
    law = LinearTimingLaw(rate=RATE)
    for _ in range(50):
        gp.step(law, DT, 0.05)
    gp.reset()
    assert gp.sigma == 1.0 and gp.sigma_dot == 0.0


@pytest.mark.parametrize('tau_s', [0.0, 0.05, 0.2])
def test_any_filter_constant_stays_consistent(tau_s):
    sig = _sigma_profile(900, seed=1)
    if tau_s == 0.0:
        sig = np.convolve(sig, np.ones(25) / 25, mode='same')   # raw must be smooth itself
        sig[:20] = 1.0
    P, V, A, _ = _run('consistent', sig, tau_s=tau_s)
    ev, ea = _fd_errors(P, V, A)
    assert np.max(ev) < 0.02 * np.max(np.linalg.norm(V, axis=1))
    assert np.max(ea) < 0.05 * np.max(np.linalg.norm(A, axis=1))


def test_the_commander_default_keeps_the_original_behaviour():
    src = open(os.path.join(HERE, 'franka_experiments', 'nodes',
                            'pentagon_qddot_commander.py')).read()
    assert "self.declare_parameter('governor_feedforward', 'original')" in src
    assert 'self._timing.step(actual_dt * self._gov_sigma)' in src


# ── Default OFF (2026-11-24, A/B/C campaign governor_abc_20261123) ─────────────

def test_the_commander_declares_the_governor_off_by_default():
    src = open(os.path.join(HERE, 'franka_experiments', 'nodes',
                            'pentagon_qddot_commander.py')).read()
    assert "self.declare_parameter('governor_enabled',   False)" in src
    assert "self.declare_parameter('governor_enabled',   True)" not in src


def test_sigma_is_one_whenever_the_governor_is_off():
    from types import SimpleNamespace
    from franka_experiments.nodes.pentagon_qddot_commander import PentagonQddotCommander
    # an obstacle well inside the governor band, fresh status: ON would slow down
    node = SimpleNamespace(gov_on=False, _cbf_stamp=100.0, gov_timeout=0.5, _cbf_dmin=0.13,
                           gov_d_full=0.225, gov_d_stop=0.12, gov_s_min=0.05)
    assert PentagonQddotCommander._governor_sigma(node, 100.1) == 1.0
    node.gov_on = True
    assert PentagonQddotCommander._governor_sigma(node, 100.1) < 1.0


def test_the_gazebo_launch_default_is_off():
    src = open(os.path.join(HERE, '..', 'franka_simulation_experiments', 'launch',
                            'gz_cbf_stack.launch.py')).read()
    assert "'phase_governor': ('false'," in src
    assert "'governor_feedforward': ('original'," in src


def _commander_params(**over):
    pytest.importorskip('launch')
    from _launch_snapshot import snapshot
    launch = os.path.join(HERE, 'launch', 'torque_control_stack.launch.py')

    def walk(x):
        if isinstance(x, dict):
            if x.get('__type__') == 'Node' and x.get('node_executable') == 'pentagon_qddot_commander':
                yield x['parameters']
            for v in x.values():
                yield from walk(v)
        elif isinstance(x, list):
            for v in x:
                yield from walk(v)
    found = list(walk(snapshot(launch, **over)))
    assert len(found) == 1
    # launch_ros carries a str parameter as YAML text ('consistent\n...\n') and
    # yaml-loads it when the node starts; compare what the node receives.
    import yaml
    return [{k: yaml.safe_load(v) if isinstance(v, str) else v for k, v in d.items()}
            for d in found[0]]


def test_the_hardware_launch_leaves_the_node_default_when_unset():
    assert _commander_params() == [{'isolation_test': False}]


@pytest.mark.parametrize('pg, ff, want', [
    ('true', '', {'governor_enabled': True}),                                     # A
    ('true', 'consistent', {'governor_enabled': True, 'governor_feedforward': 'consistent'}),  # B
    ('false', '', {'governor_enabled': False}),                                   # C, explicit
])
def test_the_hardware_launch_can_enable_the_governor_explicitly(pg, ff, want):
    assert _commander_params(phase_governor=pg, governor_feedforward=ff) == [
        dict({'isolation_test': False}, **want)]


# B2 / F-8-239: the hardware launch can turn the commander's task preview on (TPPC needs it).
def test_the_hardware_launch_task_preview_is_off_and_absent_when_unset():
    assert _commander_params(publish_task_preview='') == [{'isolation_test': False}]


@pytest.mark.parametrize('val, want', [('true', True), ('false', False)])
def test_the_hardware_launch_can_set_the_task_preview(val, want):
    assert _commander_params(publish_task_preview=val) == [
        {'isolation_test': False, 'publish_task_preview': want}]


def test_the_hardware_launch_refuses_tppc_without_the_preview():
    with pytest.raises(RuntimeError, match='publish_task_preview'):
        _commander_params(cbf_param_overrides='tppc_enabled=true')
    with pytest.raises(RuntimeError, match='publish_task_preview'):
        _commander_params(publish_task_preview='yes')
    got = _commander_params(cbf_param_overrides='tppc_enabled=true;tppc_formulation=row',
                            publish_task_preview='true')
    assert got == [{'isolation_test': False, 'publish_task_preview': True}]
