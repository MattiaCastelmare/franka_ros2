"""R8: obstacle memory on every control point (F-8-169) and with its own ḣ (F-8-166). Both opt-in."""
import os

import numpy as np
import pytest
import yaml

from _cbf_builder_harness import _Kin, make_builder, make_obstacle, run

DT = 1.0 / 30.0
BALL = np.array([0.40, -0.25, 0.45])
CPS = {'fr3_link5#0': np.array([0.40, 0.30, 0.45]),        # 0.55 m from the ball
       'fr3_link8#0': np.array([0.40, -0.05, 0.45]),       # 0.20 m
       'fr3_link8#2': np.array([0.40, -0.10, 0.45])}       # 0.15 m, processed LAST
OFF = 0.06


def _setup(**over):
    kin = _Kin()
    kin.cp_positions.update({k: v.copy() for k, v in CPS.items()})
    kw = dict(enable_obstacle_memory=True, memory_hold_s=2.0, cbf_obstacle_horizon=1.2)
    kw.update(over)
    return make_builder(kin=kin, cp_jacobian=True, **kw), kin


def _seen(v=(0.0, 0.0, 0.0), labels=tuple(CPS), **kw):
    return [make_obstacle(d=float(np.linalg.norm(CPS[k] - BALL)) - OFF, pr=CPS[k], ph=BALL, v=v, frames_seen=20,
                          track_id=10, link=k.partition('#')[0], cp_label=k, **kw) for k in labels]


def _last(b, seen, gone=5, n_seen=2, **kw):
    return run(b, lambda k: seen if k < n_seen else [], n_frames=n_seen + gone, dt=DT, **kw)


def test_the_shipped_memory_keeps_only_the_last_control_point():
    b, _ = _setup()
    con = _last(b, _seen())
    assert con.links == ('mem:fr3_link8#2',)


def test_every_control_point_that_saw_the_track_keeps_a_row():
    """fr3_link5#0 is beyond memory_trigger_gap_m: the trigger belongs to the track."""
    b, _ = _setup(memory_all_control_points=True)
    con = _last(b, _seen())
    assert set(con.links) == {f'mem:{k}' for k in CPS} and b.diag_mem_rows == 3 and b.diag_mem_held == 3


def test_the_link_that_approaches_while_hidden_is_constrained():
    """Cell R05: the ball vanishes and fr3_link5#0, not the hand, closes in."""
    b, kin = _setup(memory_all_control_points=True, memory_inflate_speed_mps=0.0)

    def stream(k):
        if k < 2:
            return _seen()
        kin.cp_positions['fr3_link5#0'] = BALL + np.array([0.0, 0.12, 0.0])
        return []
    con = run(b, stream, n_frames=4, dt=DT)
    h = dict(zip(con.links, con.h_bar))
    assert h['mem:fr3_link5#0'] == pytest.approx(0.12 - OFF - b._P.d_safe, abs=1e-9)
    assert con.d_obs_min == pytest.approx(0.12 - OFF, abs=1e-9)


def test_a_far_track_is_not_remembered_and_a_live_one_is_not_doubled():
    far, _ = _setup(memory_all_control_points=True)
    _last(far, _seen(labels=('fr3_link5#0',)))
    assert far.diag_mem_held == 0
    live, _ = _setup(memory_all_control_points=True)
    con = run(live, _seen(), n_frames=5, dt=DT)
    assert live.diag_mem_rows == 0 and not any(s.startswith('mem:') for s in con.links)


def test_everything_expires_after_the_hold():
    b, _ = _setup(memory_all_control_points=True, memory_hold_s=0.10)
    _last(b, _seen(), gone=6)
    assert b.diag_mem_held == 0 and b.diag_mem_rows == 0


def test_two_clusters_on_one_control_point_give_one_row_the_closer():
    b, _ = _setup(memory_all_control_points=True, memory_inflate_speed_mps=0.0)
    k = 'fr3_link8#2'
    far = make_obstacle(d=0.30, pr=CPS[k], ph=BALL + [0, -0.2, 0], frames_seen=20, track_id=10, link='fr3_link8',
                        v=(0, 0, 0), cp_label=k + '.2')
    con = _last(b, _seen(labels=(k,)) + [far])
    assert con.links == (f'mem:{k}',) and con.h_bar[0] == pytest.approx(0.15 - OFF - b._P.d_safe, abs=1e-9)


def test_hdot_terms_match_the_numerical_derivative_of_the_row():
    """v_obs of the row == -dh/dt at q̇ = 0, for an obstacle moving obliquely and an eroding surface."""
    v = (0.05, 0.30, -0.10)
    kw = dict(memory_all_control_points=True, memory_hdot_terms=True, memory_inflate_speed_mps=0.2)
    c0, c1 = (_last(_setup(**kw)[0], _seen(v=v), gone=g) for g in (3, 4))
    assert c0.links == c1.links and len(c0.links) == 3
    np.testing.assert_allclose(0.5 * (c0.v_obs + c1.v_obs), -(c1.h_bar - c0.h_bar) / DT, rtol=2e-3)
    assert (c0.v_obs > 0.2).all()                      # closing obstacle: more braking demanded, not less


def test_hdot_terms_are_zero_when_off_and_clamped_when_on():
    assert not _last(_setup(memory_all_control_points=True)[0], _seen(v=(0, 0.3, 0))).v_obs.any()
    b, _ = _setup(memory_hdot_terms=True, vobs_hdot_max=0.1, memory_inflate_speed_mps=0.2)
    assert _last(b, _seen(v=(0.0, 0.5, 0.0))).v_obs[0] == pytest.approx(0.1 + 0.2)


def test_new_flags_do_nothing_without_the_memory_and_ship_off():
    a = _last(make_builder(), _seen(), gone=0)
    b = _last(make_builder(memory_all_control_points=True, memory_hdot_terms=True), _seen(), gone=0)
    for f in ('A', 'h_bar', 'v_obs', 'jdot_qdot'):
        assert np.array_equal(getattr(a, f), getattr(b, f))
    here = os.path.dirname(os.path.realpath(__file__))
    with open(os.path.join(here, '..', 'config', 'fr3_control.yaml')) as f:
        p = yaml.safe_load(f)['params']
    assert (p['enable_obstacle_memory'], p['memory_all_control_points'], p['memory_hdot_terms']) == (False,) * 3
