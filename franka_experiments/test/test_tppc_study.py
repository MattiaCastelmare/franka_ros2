"""TPPC on/off campaign (2026-12-18, EXPERIMENTAL): the B arm's shadow fills the TPPC geometry and nothing else.

tppc_study_shadow makes the builder compute the closest-row geometry TPPC reads (tppc_geom, tppc_jd) with TPPC
disabled. That geometry is a QP-target input only; these tests check that it changes no row, bound or barrier
value, and that the shipped defaults are off.
"""
import os

import numpy as np
import yaml

from _cbf_builder_harness import _Kin, make_builder, make_obstacle, run

BALL = np.array([0.40, -0.25, 0.45])
CP = {'fr3_link8#0': np.array([0.40, -0.05, 0.45]), 'fr3_link5#0': np.array([0.40, 0.10, 0.45])}


def _snap(**over):
    kin = _Kin()
    kin.cp_positions.update({k: v.copy() for k, v in CP.items()})
    b = make_builder(kin=kin, cp_jacobian=True)
    for k, v in over.items():                      # the harness namespace predates these two keys
        setattr(b._P, k, v)
    obs = [make_obstacle(d=float(np.linalg.norm(CP[k] - BALL)) - 0.06, pr=CP[k], ph=BALL, v=(0.0, 0.1, 0.0),
                         frames_seen=20, track_id=3, link=k.partition('#')[0], cp_label=k) for k in CP]
    return run(b, obs, n_frames=4, qdot=0.2)


def test_shadow_fills_the_tppc_geometry_and_changes_no_row():
    off = _snap(tppc_enabled=False, tppc_study_shadow=False)
    shadow = _snap(tppc_enabled=False, tppc_study_shadow=True)
    on = _snap(tppc_enabled=True, tppc_study_shadow=False)
    assert off.tppc_geom is None
    assert shadow.tppc_geom is not None and on.tppc_geom is not None
    assert shadow.tppc_geom[3] == on.tppc_geom[3]                       # same closest row
    for f in ('A', 'h_bar', 'jdot_qdot', 'group', 'links'):
        a, b = getattr(off, f), getattr(shadow, f)
        if isinstance(a, np.ndarray):
            assert np.array_equal(a, b), f
        else:
            assert a == b, f


def test_shipped_defaults_are_off():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'fr3_control.yaml')) as fh:
        y = yaml.safe_load(fh)
    p = y['params']
    assert p['tppc_study_shadow'] is False
    assert p['tppc_study_log'] == 'off'
