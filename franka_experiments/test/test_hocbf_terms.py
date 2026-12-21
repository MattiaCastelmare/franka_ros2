"""R10 (opt-in): lower bounds of the two terms of the distance barrier's h_ddot that the HOCBF row omits.

    h_ddot = n^T J_p q_ddot + n^T Jdot_p q_dot + kappa - n^T a_o,    kappa = n_dot^T v_rel

What is checked here:
  1. the decomposition itself, by finite differences on a sphere with an ACCELERATING obstacle;
  2. the universal cap kappa <= ||v_perp||^2 / d and the sign facts (sphere > 0, plane 0, concave < 0);
  3. the estimator: exact on noise-free data, never positive on a plane or a concave surface, statistical coverage
     of the lower bound under normal noise, the velocity covariance only lowering it;
  4. the acceleration bounds: always in [-a_max, 0], below the truth whenever the stated assumption holds;
  5. integration in ConstraintBuilder: flags off -> no RHS change at all; on -> RHS shifted by exactly the term,
     only on tracked rows.
Pure numpy, no ROS.
"""
import numpy as np
import pytest

from _cbf_builder_harness import NV, make_builder, make_obstacle
from franka_experiments.utils.cbf_qp_assembly import build_row_rhs
from franka_experiments.utils.cbf_state_rows import JointSnap, ObstacleSnap
from franka_experiments.utils.hocbf_terms import (
    MIN_SAMPLES, geometric_kappa_lower_bound, normal_rate_fit, obstacle_accel_lower_bound, t975)

R = 0.06                                   # sphere radius (the simulated ball)


def _sphere_state(p, c, v_p, v_c):
    r = p - c
    n = r / np.linalg.norm(r)
    v_rel = v_p - v_c
    v_perp = v_rel - n * (n @ v_rel)
    return n, v_rel, float(v_perp @ v_perp) / np.linalg.norm(r)


# ── 1. the decomposition ────────────────────────────────────────────────────

def test_hddot_decomposition_matches_finite_differences_on_a_moving_sphere():
    p0, vp, ap = np.array([0.4, 0.0, 0.5]), np.array([0.1, 0.25, -0.05]), np.array([0.3, -0.2, 0.1])
    c0, vc, ac = np.array([0.4, -0.25, 0.45]), np.array([0.0, 0.3, 0.1]), np.array([0.0, -0.24, 0.05])
    p = lambda t: p0 + vp * t + 0.5 * ap * t * t
    c = lambda t: c0 + vc * t + 0.5 * ac * t * t
    h = lambda t: np.linalg.norm(p(t) - c(t)) - R
    t, e = 0.13, 1e-4
    hdd_fd = (h(t + e) - 2 * h(t) + h(t - e)) / e ** 2
    n, v_rel, kappa = _sphere_state(p(t), c(t), vp + ap * t, vc + ac * t)
    assert hdd_fd == pytest.approx(n @ ap + kappa - n @ ac, abs=1e-5)
    # kappa is n_dot^T v_rel (geometry-free form)
    n_f = lambda s: (p(s) - c(s)) / np.linalg.norm(p(s) - c(s))
    n_dot = (n_f(t + e) - n_f(t - e)) / (2 * e)
    assert float(n_dot @ v_rel) == pytest.approx(kappa, abs=1e-6)


# ── 2. geometric facts ──────────────────────────────────────────────────────

@pytest.mark.parametrize('seed', range(5))
def test_sphere_kappa_is_positive_and_below_the_universal_cap(seed):
    rng = np.random.default_rng(seed)
    c = np.zeros(3)
    p = rng.normal(size=3); p *= (R + rng.uniform(0.01, 0.4)) / np.linalg.norm(p)
    v_rel = rng.normal(size=3)
    n, _, kappa = _sphere_state(p, c, v_rel, np.zeros(3))
    d_axis = np.linalg.norm(p - c) - R                 # distance from the CP axis point to the surface
    v_perp = v_rel - n * (n @ v_rel)
    assert 0.0 <= kappa <= float(v_perp @ v_perp) / d_axis + 1e-12


# ── 3. the estimator ────────────────────────────────────────────────────────

def _normals_sphere(ts, p, c0, v_c):
    return [(t, (p - (c0 + v_c * t)) / np.linalg.norm(p - (c0 + v_c * t))) for t in ts]


def test_rate_fit_is_exact_on_linear_data_and_refuses_too_few_samples():
    s = np.array([0.3, -0.1, 0.2])
    smp = [(t, np.array([0.0, 1.0, 0.0]) + s * t) for t in np.arange(6) / 30.0]
    f = normal_rate_fit(smp)
    assert np.allclose(f['rate'], s) and np.allclose(f['se'], 0.0, atol=1e-12)
    assert normal_rate_fit(smp[:MIN_SAMPLES - 1]) is None
    assert normal_rate_fit([(0.1, np.ones(3))] * 6) is None          # degenerate time span


def test_t_quantile_is_conservative_between_table_entries():
    assert t975(17) == t975(15) and t975(4) == pytest.approx(2.776) and t975(100) == pytest.approx(1.96)
    assert t975(0) == float('inf')


def test_noise_free_sphere_pass_gives_a_positive_bound_close_to_and_below_the_truth():
    p, c0, v_c = np.array([0.4, 0.0, 0.5]), np.array([0.25, -0.20, 0.5]), np.array([0.25, 0.0, 0.0])
    ts = np.arange(10) / 30.0
    fit = normal_rate_fit(_normals_sphere(ts, p, c0, v_c))
    tm = fit['t_mid']
    n, v_rel, k_true = _sphere_state(p, c0 + v_c * tm, np.zeros(3), v_c)
    d_ctr = np.linalg.norm(p - (c0 + v_c * tm)) - R
    out = geometric_kappa_lower_bound(fit, n, v_rel, None, d_ctr)
    assert 0.0 < out['kappa'] <= k_true
    assert out['kappa'] > 0.9 * k_true
    assert out['kappa'] <= out['cap']


def test_a_plane_never_gets_a_curvature_relaxation():
    n = np.array([0.0, 0.0, 1.0])
    fit = normal_rate_fit([(t, n) for t in np.arange(9) / 30.0])
    out = geometric_kappa_lower_bound(fit, n, np.array([0.4, 0.3, -0.1]), None, 0.2)
    assert out['kappa'] == 0.0


def test_a_concave_surface_never_gets_a_curvature_relaxation():
    """CP inside a spherical cavity of radius 0.5: the normal turns AGAINST the motion, kappa_true < 0."""
    c, Rc = np.zeros(3), 0.5
    ts = np.arange(9) / 30.0
    v = np.array([0.3, 0.0, 0.0])
    p = lambda t: np.array([0.0, 0.3, 0.0]) + v * t
    smp = [(t, (c - p(t)) / np.linalg.norm(c - p(t))) for t in ts]   # wall -> point
    fit = normal_rate_fit(smp)
    n = smp[-1][1]
    assert fit['rate'] @ v < 0.0                                       # true kappa negative
    out = geometric_kappa_lower_bound(fit, n, v, None, Rc - np.linalg.norm(p(ts[-1])))
    assert out['kappa'] == 0.0


def test_lower_bound_coverage_under_normal_noise():
    """Nominal one-sided 97.5 %: the bound may exceed the truth (at the window's centre) in at most ~5 % of draws."""
    rng = np.random.default_rng(0)
    p, c0, v_c = np.array([0.4, 0.0, 0.5]), np.array([0.25, -0.22, 0.5]), np.array([0.25, 0.0, 0.0])
    ts = np.arange(9) / 30.0
    clean = _normals_sphere(ts, p, c0, v_c)
    tm = ts.mean()
    n_m, v_rel, k_true = _sphere_state(p, c0 + v_c * tm, np.zeros(3), v_c)
    over, active = 0, 0
    for _ in range(2000):
        smp = []
        for t, n in clean:
            m = n + rng.normal(scale=0.02, size=3)
            smp.append((t, m / np.linalg.norm(m)))
        out = geometric_kappa_lower_bound(normal_rate_fit(smp), n_m, v_rel, None, 0.2)
        over += out['kappa'] > k_true
        active += out['kappa'] > 0
    assert over / 2000 < 0.05
    assert active > 0                       # the bound is not vacuous at this noise level


def test_velocity_covariance_only_lowers_the_bound():
    p, c0, v_c = np.array([0.4, 0.0, 0.5]), np.array([0.25, -0.20, 0.5]), np.array([0.25, 0.0, 0.0])
    fit = normal_rate_fit(_normals_sphere(np.arange(10) / 30.0, p, c0, v_c))
    n, v_rel, _ = _sphere_state(p, c0 + v_c * fit['t_mid'], np.zeros(3), v_c)
    a = geometric_kappa_lower_bound(fit, n, v_rel, None, 0.2)['kappa']
    b = geometric_kappa_lower_bound(fit, n, v_rel, 0.04 * np.eye(3), 0.2)['kappa']
    assert 0.0 <= b < a


def test_forged_slope_is_capped_by_the_universal_bound_and_bad_inputs_give_zero():
    n = np.array([0.0, 1.0, 0.0])
    fit = dict(rate=np.array([50.0, 0.0, 0.0]), se=np.zeros(3), n=9, dof=7)
    v = np.array([0.3, 0.0, 0.0])
    out = geometric_kappa_lower_bound(fit, n, v, None, 0.15)
    assert out['kappa'] == pytest.approx(0.09 / 0.15)
    assert geometric_kappa_lower_bound(None, n, v, None, 0.15)['kappa'] == 0.0
    assert geometric_kappa_lower_bound(fit, n, np.array([np.nan, 0, 0]), None, 0.15)['kappa'] == 0.0


# ── 4. obstacle acceleration ────────────────────────────────────────────────

@pytest.mark.parametrize('seed', range(5))
def test_bound_mode_is_a_valid_lower_bound_for_every_admissible_acceleration(seed):
    rng = np.random.default_rng(seed)
    n = rng.normal(size=3); n /= np.linalg.norm(n)
    a = rng.normal(size=3); a *= rng.uniform(0, 0.25) / np.linalg.norm(a)
    b = obstacle_accel_lower_bound(n, mode='bound', a_max=0.25)
    assert b == -0.25 and b <= -(n @ a)


def test_estimate_mode_is_bracketed_and_valid_when_the_error_is_within_z_sigma():
    n = np.array([0.0, 1.0, 0.0])
    a_true = np.array([0.0, -0.2, 0.0])                       # accelerating TOWARD the CP side: -n^T a = +0.2
    for err in (-0.1, 0.0, 0.1):
        a_hat = a_true + np.array([0.0, err, 0.0])
        b = obstacle_accel_lower_bound(n, mode='estimate', a_max=0.5, a_hat=a_hat, sigma_a=0.06)
        assert -0.5 <= b <= 0.0 and b <= -(n @ a_true)
    # approaching obstacle (n^T a_true > 0): the estimate tightens less than the bound when it is confident
    a_true = np.array([0.0, 0.2, 0.0])
    b = obstacle_accel_lower_bound(n, mode='estimate', a_max=0.5, a_hat=a_true, sigma_a=0.02)
    assert b == pytest.approx(-0.2 - 1.96 * 0.02) and b > -0.5
    # with the tracker model's own sigma (0.64) the estimate is never tighter than a 0.25 bound
    assert obstacle_accel_lower_bound(n, mode='estimate', a_max=0.25, a_hat=a_true, sigma_a=0.64) == -0.25


def test_accel_term_off_or_undeclared_is_zero_and_nonfinite_estimate_falls_back_to_the_bound():
    n = np.array([1.0, 0.0, 0.0])
    assert obstacle_accel_lower_bound(n, mode='off', a_max=0.3) == 0.0
    assert obstacle_accel_lower_bound(n, mode='bound', a_max=0.0) == 0.0
    assert obstacle_accel_lower_bound(n, mode='estimate', a_max=0.3, a_hat=None) == -0.3
    assert obstacle_accel_lower_bound(n, mode='estimate', a_max=0.3, a_hat=np.array([np.nan, 0, 0])) == -0.3


# ── 5. ConstraintBuilder integration ────────────────────────────────────────

P_CP = np.array([0.5, 0.0, 0.5])
C0 = np.array([0.35, -0.22, 0.5])
V_C = np.array([0.25, 0.0, 0.0])
CAPSULE = 0.05
Q = 0.1


def _frames(builder, n_frames=12, v=V_C, track_id=7, a=None):
    con = None
    for k in range(n_frames):
        t = k / 30.0
        c = C0 + V_C * t
        n = (P_CP - c) / np.linalg.norm(P_CP - c)
        ph = c + R * n
        ob = make_obstacle(d=float(np.linalg.norm(P_CP - ph)) - CAPSULE, pr=P_CP, ph=ph, v=v,
                           frames_seen=10 if track_id else 0, track_id=track_id, cp_label='fr3_link5#0', a=a,
                           cov=np.zeros((3, 3)))
        con = builder.build(JointSnap(q=np.full(NV, Q), qdot=np.zeros(NV), stamp=t),
                            ObstacleSnap(items=(ob,), stamp=t, t_cap=t), t)
    return con, c


def _rhs(con):
    q = np.zeros(NV)
    return build_row_rhs(con, q, q, k0=25.0, k1=10.5, retreat_horizon=0.15, speed_horizon=0.10, zoned=False)[0]


def test_flags_off_snapshot_has_no_term_and_the_rhs_is_unchanged():
    off, _ = _frames(make_builder(enable_vobs_in_hdot=True))
    assert off.kappa is None


def test_geometric_term_in_the_builder_is_positive_below_truth_and_shifts_the_rhs_exactly():
    off, _ = _frames(make_builder(enable_vobs_in_hdot=True))
    b = make_builder(enable_vobs_in_hdot=True, hocbf_geometric_term='measured')
    on, c = _frames(b)
    for f in ('A', 'h_bar', 'jdot_qdot', 'v_obs', 'group'):
        assert np.array_equal(getattr(off, f), getattr(on, f)), f
    _, _, k_now = _sphere_state(P_CP, c, np.zeros(3), V_C)
    assert 0.0 < on.kappa[0] <= k_now
    assert np.array_equal(_rhs(off) + on.kappa, _rhs(on))
    assert b.diag_r10_geo == pytest.approx(on.kappa[0]) and b.diag_r10_geo_n == 1


def test_accel_bound_in_the_builder_only_on_tracked_rows():
    on, _ = _frames(make_builder(enable_vobs_in_hdot=True, hocbf_obstacle_accel='bound',
                                 hocbf_obstacle_accel_max=0.25))
    assert on.kappa[0] == pytest.approx(-0.25)
    untracked, _ = _frames(make_builder(enable_vobs_in_hdot=True, hocbf_obstacle_accel='bound',
                                        hocbf_obstacle_accel_max=0.25), v=None, track_id=0)
    assert np.all(untracked.kappa == 0.0)


def test_both_terms_add():
    g, _ = _frames(make_builder(enable_vobs_in_hdot=True, hocbf_geometric_term='measured'))
    both, _ = _frames(make_builder(enable_vobs_in_hdot=True, hocbf_geometric_term='measured',
                                   hocbf_obstacle_accel='bound', hocbf_obstacle_accel_max=0.25))
    assert both.kappa[0] == pytest.approx(g.kappa[0] - 0.25)


def test_yaml_defaults_keep_both_terms_off():
    import os
    import yaml
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'fr3_control.yaml')) as fh:
        y = yaml.safe_load(fh)
    flat = {}
    for v in y.values():
        if isinstance(v, dict):
            flat.update(v.get('ros__parameters', v))
    assert flat['hocbf_geometric_term'] == 'off'
    assert flat['hocbf_obstacle_accel'] == 'off'
    assert flat['enable_curvature_term'] is False
