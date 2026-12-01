"""SHP-2 state-governor study (experiment/cbf-reactivity, 2026-11-24).

Three groups:

* the reversible switches added for the study (per-term ablation, shadow build) and the proof that
  their defaults reproduce the shipped governor exactly;
* numerical reproductions of behaviour found in the code analysis (SHP2_ANALYSIS.md). These
  assert what the CURRENT code does — they are reproductions, not specifications, so a later
  correction is expected to change them deliberately;
* the diagnostic-row layout.
"""
import types

import numpy as np
import pytest

from franka_experiments.utils.cbf_hard_limits import FR3_VEL_Q_REF_UPPER, fr3_velocity_envelope
from franka_experiments.utils.cbf_zones import smoothstep
from franka_experiments.utils.state_governor import (
    StateGovernor, directional_fade, governor_from_params)

Q0 = np.array([0.0, -0.70, 0.0, -2.35, 0.0, 1.57, 0.70])
SHIPPED = dict(qdot_band=0.30, sigma_floor=0.05, sigma_band=0.04, sc_margin=0.02, sc_band=0.04,
               resume_s=0.5, envelope_margin=0.65)


def _params(**kw):
    base = dict(state_governor_enabled=True, governor_qdot_band=0.30, singularity_sigma_floor=0.05,
                governor_sigma_band=0.04, self_collision_row_margin=0.02, governor_sc_band=0.04,
                governor_resume_s=0.5, governor_envelope_margin=0.65)
    base.update(kw)
    return types.SimpleNamespace(**base)


def _reference_weight(q, qdot, sigma, d_sc):
    """The shipped formula, restated independently of the module (pre-SHP-2 code)."""
    up, lo = fr3_velocity_envelope(q, margin=0.65)
    bound = np.where(qdot >= 0.0, up, -lo)
    m_v = float(np.min(bound - np.abs(qdot)))
    return (smoothstep(m_v, 0.0, 0.30), smoothstep(sigma - 0.05, 0.0, 0.04),
            smoothstep(d_sc - 0.02, 0.0, 0.04))


# ── switches ────────────────────────────────────────────────────────────────

def test_defaults_reproduce_the_shipped_weights_bit_for_bit():
    rng = np.random.default_rng(7)
    g = StateGovernor(**SHIPPED)
    for _ in range(300):
        q = Q0 + rng.uniform(-1.0, 1.0, 7)
        qd = rng.uniform(-2.0, 2.0, 7)
        s, d = rng.uniform(0.0, 0.2), rng.uniform(-0.05, 0.2)
        st = g.weight(q=q, qdot=qd, sigma=s, d_sc=d, dt=0.01)
        assert st.weights == _reference_weight(q, qd, s, d)
        assert st.raw_weights == st.weights
        assert st.target == min(st.weights)


@pytest.mark.parametrize('off', [0, 1, 2])
def test_a_disabled_term_contributes_one_but_keeps_its_raw_weight(off):
    terms = [True, True, True]
    terms[off] = False
    g = StateGovernor(**SHIPPED, terms_enabled=tuple(terms))
    qd = np.zeros(7)
    qd[0] = 1.65                                  # inside the velocity band
    st = g.weight(q=Q0, qdot=qd, sigma=0.06, d_sc=0.03, dt=0.01)
    assert st.weights[off] == 1.0
    assert st.raw_weights[off] < 1.0
    assert st.binding != ('vel', 'sing', 'sc')[off]
    assert st.target == min(st.weights)


def test_all_terms_off_never_fades():
    g = StateGovernor(**SHIPPED, terms_enabled=(False, False, False))
    st = g.weight(q=Q0, qdot=np.full(7, 3.0), sigma=0.0, d_sc=-0.1, dt=0.01)
    assert st.w == 1.0 and st.binding == '-'
    assert max(st.raw_weights) == 0.0


def test_from_params_off_returns_none_and_shadow_builds_anyway():
    P = _params(state_governor_enabled=False)
    assert governor_from_params(P) is None
    sh = governor_from_params(P, shadow=True)
    assert isinstance(sh, StateGovernor) and sh.terms_enabled == (True, True, True)


def test_from_params_reads_the_per_term_switches_with_true_as_default():
    assert governor_from_params(_params()).terms_enabled == (True, True, True)
    P = _params(governor_vel_enabled=False, governor_sing_enabled=True, governor_sc_enabled=False)
    assert governor_from_params(P).terms_enabled == (False, True, False)


def test_shipped_yaml_keeps_the_governor_and_every_term_on_and_diag_off():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')
    with open(path) as f:
        blk = yaml.safe_load(f)['params']
    assert blk['state_governor_enabled'] is True
    assert blk['state_governor_directional'] is True
    assert (blk['governor_vel_enabled'], blk['governor_sing_enabled'],
            blk['governor_sc_enabled']) == (True, True, True)
    assert blk['state_governor_diag'] is False


# ── reproductions (current behaviour, SHP2_ANALYSIS.md §5) ──────────────────

def test_F315_stopped_joint_scored_on_the_upper_side_only():
    """F-3-15: q̇ = 0 exactly uses the UPPER envelope. Joint 6 parked at 4.50 (inside its limit
    4.6216 and the filter's position box 4.5716, 0.02 below q_ref,up 4.5205)."""
    g = StateGovernor(**SHIPPED)
    q = Q0.copy()
    q[5] = 4.50
    assert FR3_VEL_Q_REF_UPPER[5] == pytest.approx(4.5205)
    m0 = g.velocity_margin(q, np.zeros(7))
    qd = np.zeros(7)
    qd[5] = -1e-6
    m_neg = g.velocity_margin(q, qd)
    assert m0 == pytest.approx(0.081, abs=2e-3)       # w_v ~ 0.18 for a parked joint
    assert smoothstep(m0, 0.0, 0.30) == pytest.approx(0.18, abs=0.02)
    assert m_neg > 1.0                                 # w_v = 1 one micro-rad/s the other way


def test_sign_noise_chatter_at_both_references():
    """Beyond F-3-15's exact zero: ANY sign of a noise-level q̇ selects a different side, so a joint
    parked near a reference sees w_v flip between ~0 and 1 with the sign of its velocity noise. Upper
    side (j6 at 4.52 = q_ref,up) and lower side (j6 at 0.5409 = q_ref,lo)."""
    g = StateGovernor(**SHIPPED)
    for q6, bad_sign in ((4.5205, +1.0), (0.54092, -1.0)):
        q = Q0.copy()
        q[5] = q6
        w = {}
        for s in (+1.0, -1.0):
            qd = np.zeros(7)
            qd[5] = s * 1e-4
            w[s] = smoothstep(g.velocity_margin(q, qd), 0.0, 0.30)
        assert w[bad_sign] < 0.01 and w[-bad_sign] == 1.0


def test_ramp_after_a_directional_event_reports_no_binding_term():
    """D1: after a sing/sc event the margins recover, target returns to 1 and binding becomes '-'
    while w is still ramping. cbf_safety_filter._qp_tick picks the DIRECTIONAL branch only for
    binding in ('sing', 'sc'), so every ramp tick is a SCALAR fade of the whole task (and multiplies
    w_task) although the event that started it was directional."""
    g = StateGovernor(**SHIPPED)
    st = g.weight(q=Q0, qdot=np.zeros(7), sigma=0.04, d_sc=0.2, dt=0.01)
    assert st.w == 0.0 and st.binding == 'sing'
    ramp = [g.weight(q=Q0, qdot=np.zeros(7), sigma=0.15, d_sc=0.2, dt=0.01) for _ in range(60)]
    during = [s for s in ramp if s.w < 1.0]
    assert len(during) == 49                           # 0.5 s ramp at 100 Hz
    assert all(s.binding == '-' and s.target == 1.0 for s in during)


def test_directional_mode_drops_the_velocity_term_when_another_term_binds():
    """D2: binding is the argmin of the three weights; in directional mode only the binding family's
    rows are used. With w_v = 0.2 (joint 1 in the velocity band) and w_s = 0 (binding sing), the
    filter applies directional_fade along the sigma row only. If that row has no joint-1 component
    (sigma_min does not depend on q1), joint 1 is neither faded nor braked."""
    g = StateGovernor(**SHIPPED)
    qd = np.zeros(7)
    qd[0] = 1.62
    st = g.weight(q=Q0, qdot=qd, sigma=0.05, d_sc=0.2, dt=0.01)
    assert st.binding == 'sing' and st.weights[0] < 0.3 and st.w == 0.0
    a_sing = np.array([[0.0, 0.3, 0.0, 0.5, 0.0, -0.2, 0.0]])      # no q1 component
    nom = np.array([2.0, 0.1, 0.0, 0.2, 0.0, 0.0, 0.0])            # task still pushing joint 1
    out = directional_fade(nom, qd, a_sing, 1.0 - st.w, 3.0)
    assert out[0] == nom[0]                                         # joint 1 untouched
    scalar = st.weights[0] * nom + (1 - st.weights[0]) * (-3.0 * qd)
    assert scalar[0] < 0.0                                          # what the velocity term alone asks


def test_directional_fade_sequential_rows_can_leave_a_descending_component():
    """Rows are processed one after another (not a joint projection). With two non-orthogonal rows the
    second removal can re-introduce a negative component on the first. Magnitude, not sign, of this
    effect is what SHP2_ANALYSIS.md bounds; here only its existence is pinned."""
    a1 = np.array([1.0, 0.0, 0, 0, 0, 0, 0])
    a2 = np.array([-1.0, 1.0, 0, 0, 0, 0, 0]) / np.sqrt(2)     # obtuse to a1
    nom = np.array([0.1, -2.0, 0, 0, 0, 0, 0])                  # a1 . nom > 0: a1 leaves it alone
    out = directional_fade(nom, np.zeros(7), np.stack([a1, a2]), 1.0, 3.0)
    assert a2 @ out >= -1e-12
    assert a1 @ out < 0.0


def test_velocity_term_is_also_a_position_term():
    """The envelope shrinks with distance to q_ref, so a joint moving slowly TOWARD a limit fades the
    task although its speed is far below every velocity limit (joint 6 at 4.49, q̇6 = +0.05)."""
    g = StateGovernor(**SHIPPED)
    q = Q0.copy()
    q[5] = 4.49
    qd = np.zeros(7)
    qd[5] = 0.05
    w = smoothstep(g.velocity_margin(q, qd), 0.0, 0.30)
    assert w < 0.5
    qd[5] = -0.05                                      # same speed, away from the limit
    assert smoothstep(g.velocity_margin(q, qd), 0.0, 0.30) == 1.0


# ── diagnostic row layout ───────────────────────────────────────────────────

def test_diag_field_list_is_fixed_width_and_unique():
    from franka_experiments.nodes.cbf_safety_filter import CBFSafetyFilter
    f = CBFSafetyFilter.GOV_DIAG_FIELDS
    assert len(f) == 29 + 21
    assert len(set(f)) == len(f)
    assert f[:4] == ('t', 'applied', 'w', 'target')


# ── config C (experimental correction; default off) ─────────────────────────

def test_deadband_default_zero_is_the_shipped_margin():
    g0 = StateGovernor(**SHIPPED)
    g1 = StateGovernor(**SHIPPED, qdot_deadband=0.0)
    rng = np.random.default_rng(3)
    for _ in range(200):
        q = Q0 + rng.uniform(-1.0, 1.0, 7)
        qd = rng.uniform(-0.05, 0.05, 7)
        assert np.array_equal(g0.velocity_margins(q, qd), g1.velocity_margins(q, qd))


def test_deadband_removes_the_sign_noise_flip_but_keeps_real_motion_scored():
    g = StateGovernor(**SHIPPED, qdot_deadband=0.02)
    q = Q0.copy()
    q[5] = 4.50
    w = []
    for v in (0.0, 1e-4, -1e-4, 0.019, -0.019):
        qd = np.zeros(7)
        qd[5] = v
        w.append(smoothstep(g.velocity_margin(q, qd), 0.0, 0.30))
    assert min(w) == 1.0                                # parked joint: no fade, either sign
    qd = np.zeros(7)
    qd[5] = 0.05                                        # really moving toward the reference
    assert smoothstep(g.velocity_margin(q, qd), 0.0, 0.30) < 0.5


def test_from_params_reads_the_deadband():
    assert governor_from_params(_params()).qdot_deadband == 0.0
    assert governor_from_params(_params(governor_qdot_deadband=0.02)).qdot_deadband == 0.02


def test_shipped_yaml_keeps_config_c_off():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')
    with open(path) as f:
        blk = yaml.safe_load(f)['params']
    assert blk['state_governor_mode_fix'] is False
    assert blk['governor_qdot_deadband'] == 0.0
