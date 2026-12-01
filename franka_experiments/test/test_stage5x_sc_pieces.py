"""Stage 5 extension (experiment/cbf-reactivity, 2026-11-27): endpoint-piece self-collision rows
(``self_collision_pieces``).

* ``off`` (default) returns exactly the pre-extension rows and row keys;
* an unknown mode is refused;
* every piece row is a valid lower-level barrier: h_piece >= h_pair, its gradient matches a
  central difference of the piece gap, and in ``exact`` mode its ḧ matches a second difference;
* ``evaluate_pairs`` with (k, p) keys reproduces build()'s piece rows, and the per-tick refresher
  is the identity at the snapshot state with piece rows present;
* the capsule-axis distance is the minimum of the line-line distance and the four pieces.

Real FR3 capsule model (Pinocchio, franka_description); no ROS graph.
"""
import numpy as np
import pinocchio as pin
import pytest

from franka_experiments.utils.cbf_state_rows import (
    FR3_JOINTS, G_SC, SC_PIECE_MODES, _closest_on_segment, build_self_collision_builder)
from franka_experiments.utils.kinematics import CBFKinematics, build_urdf_with_sc
from franka_experiments.utils.sc_tick_refresh import ScTickRefresher
from franka_experiments.utils.self_collision import segment_segment_closest

SC_URDF = build_urdf_with_sc(hand=True, safety_distance=0.0)
KIN = CBFKinematics(pin.buildModelFromUrdf(SC_URDF))
QI = [KIN.model.joints[KIN.model.getJointId(j)].idx_q for j in FR3_JOINTS]
VI = [KIN.model.joints[KIN.model.getJointId(j)].idx_v for j in FR3_JOINTS]
LO = KIN.model.lowerPositionLimit[QI]
HI = KIN.model.upperPositionLimit[QI]


def _exclude():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')
    with open(path) as f:
        return [str(s) for s in yaml.safe_load(f)['params']['self_collision_exclude_pairs']]


EXCL = _exclude()


def _builder(pieces='off', mode='coded', horizon=0.10, max_rows=8, **kw):
    if pieces is None:
        return build_self_collision_builder(SC_URDF, KIN.resolve_frame_id, arm_v_ids=VI,
                                            exclude_pairs=EXCL, margin=0.02, horizon=horizon,
                                            max_rows=max_rows, cdot_mode=mode, **kw)
    return build_self_collision_builder(SC_URDF, KIN.resolve_frame_id, arm_v_ids=VI,
                                        exclude_pairs=EXCL, margin=0.02, horizon=horizon,
                                        max_rows=max_rows, cdot_mode=mode, pieces=pieces, **kw)


def _full(q7, v7=None):
    qf = pin.neutral(KIN.model)
    vf = np.zeros(KIN.model.nv)
    qf[QI] = q7
    if v7 is not None:
        vf[VI] = v7
    return qf, vf


def _states(n, seed, need_piece=True, mode='coded'):
    rng = np.random.default_rng(seed)
    out, tries = [], 0
    while len(out) < n and tries < 40000:
        tries += 1
        q = LO + 0.05 * (HI - LO) + rng.random(7) * 0.9 * (HI - LO)
        qd, qdd = rng.uniform(-1, 1, 7), rng.uniform(-3, 3, 7)
        b = _builder('endpoints', mode)
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        rows = b.build(KIN, vf)
        if rows and (b.last_n_piece_rows > 0 or not need_piece):
            out.append((b, q, qd, qdd, rows, b.last_row_pairs))
    assert len(out) == n
    return out


def test_modes_and_validation():
    assert SC_PIECE_MODES == ('off', 'endpoints')
    with pytest.raises(ValueError):
        _builder('sometimes')


def test_off_is_the_pre_extension_builder_bit_for_bit():
    rng = np.random.default_rng(3)
    n_rows = 0
    for _ in range(400):
        q = LO + 0.05 * (HI - LO) + rng.random(7) * 0.9 * (HI - LO)
        qd = rng.uniform(-1, 1, 7)
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        b0, b1 = _builder(None), _builder('off')
        r0, r1 = b0.build(KIN, vf, stamp=1.0), b1.build(KIN, vf, stamp=1.0)
        assert b0.last_row_pairs == b1.last_row_pairs
        assert b1.last_n_piece_rows == 0
        assert len(r0) == len(r1)
        for x, y in zip(r0, r1):
            assert np.array_equal(x[0], y[0]) and x[1] == y[1] and x[2] == y[2] and x[3] == y[3]
        n_rows += len(r0)
    assert n_rows > 20


def test_closest_on_segment():
    a, b = np.zeros(3), np.array([1.0, 0, 0])
    assert np.allclose(_closest_on_segment(np.array([0.3, 1, 0]), a, b), [0.3, 0, 0])
    assert np.allclose(_closest_on_segment(np.array([-2, 1, 0]), a, b), a)
    assert np.allclose(_closest_on_segment(np.array([5, 1, 0]), a, b), b)
    assert np.allclose(_closest_on_segment(np.array([5, 1, 0]), a, a), a)   # degenerate


def test_distance_is_the_minimum_of_the_pieces():
    rng = np.random.default_rng(7)
    for _ in range(2000):
        a0, a1, b0, b1 = rng.normal(size=(4, 3))
        if rng.random() < 0.3:                      # near-parallel cases
            b1 = b0 + (a1 - a0) * rng.uniform(0.5, 1.5) + 1e-3 * rng.normal(size=3)
        _, _, d = segment_segment_closest(a0, a1, b0, b1)
        pieces = [np.linalg.norm(a0 - _closest_on_segment(a0, b0, b1)),
                  np.linalg.norm(a1 - _closest_on_segment(a1, b0, b1)),
                  np.linalg.norm(b0 - _closest_on_segment(b0, a0, a1)),
                  np.linalg.norm(b1 - _closest_on_segment(b1, a0, a1))]
        assert d <= min(pieces) + 1e-12            # d is a lower bound of every piece
        # line-line candidate (both interior) completes the minimum
        u, w, r = a1 - a0, b1 - b0, a0 - b0
        A = np.array([[u @ u, -u @ w], [-u @ w, w @ w]])
        if abs(np.linalg.det(A)) > 1e-9:
            s, t = np.linalg.solve(A, [-u @ r, w @ r])
            if 0 < s < 1 and 0 < t < 1:
                pieces.append(np.linalg.norm(a0 + s * u - b0 - t * w))
        assert abs(d - min(pieces)) < 1e-9


def test_piece_rows_are_valid_and_exact():
    eps = 1e-6
    for b, q, qd, qdd, rows, keys in _states(25, 11):
        pair_h = {k: r[1] for r, k in zip(rows, keys) if not isinstance(k, tuple)}
        for (a, h, c, lbl), key in zip(rows, keys):
            if not isinstance(key, tuple):
                continue
            k, p = key
            assert '#p' in lbl
            assert h >= pair_h[k] - 1e-12              # a piece is never below the pair
            # gradient: central difference of the piece gap along q̇
            gp = []
            for sgn in (+1, -1):
                qf, vf = _full(q + sgn * eps * qd)
                KIN.update(qf, vf, with_jdot=False)
                b._world_endpoints(KIN)
                gp.append(b._piece_points(k, p, b._w1, b._w2)[2])
            assert abs((gp[0] - gp[1]) / (2 * eps) - a @ qd) < 1e-6


def test_exact_piece_hddot_matches_second_differences():
    dt = 1e-4
    errs = []
    for b, q, qd, qdd, rows, keys in _states(20, 23, mode='exact'):
        for (a, h, c, lbl), key in zip(rows, keys):
            if not isinstance(key, tuple):
                continue
            k, p = key
            g = []
            for t in (-dt, 0.0, dt):
                qf, vf = _full(q + qd * t + 0.5 * qdd * t * t)
                KIN.update(qf, vf, with_jdot=False)
                b._world_endpoints(KIN)
                g.append(b._piece_points(k, p, b._w1, b._w2)[2])
            fd = (g[0] - 2 * g[1] + g[2]) / dt ** 2
            errs.append(abs(fd - (a @ qdd + c)))
    assert errs and max(errs) < 1e-3


def test_evaluate_pairs_and_refresher_with_pieces():
    for b, q, qd, qdd, rows, keys in _states(10, 31):
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        got_rows, got_keys, gaps = b.evaluate_pairs(KIN, vf, list(keys))
        assert tuple(got_keys) == tuple(keys)
        for x, y in zip(rows, got_rows):
            assert np.allclose(x[0], y[0], atol=1e-12) and abs(x[1] - y[1]) < 1e-12
            assert abs(x[2] - y[2]) < 1e-9 and x[3] == y[3]
        # refresher at the snapshot state = identity on the G_SC rows
        from types import SimpleNamespace

        class Con(SimpleNamespace):
            def _replace(self, **kw):
                d = dict(self.__dict__)
                d.update(kw)
                return Con(**d)
        n = len(rows)
        A = np.array([r[0] for r in rows])
        con = Con(A=A, h_bar=np.array([r[1] for r in rows]), jdot_qdot=np.array([r[2] for r in rows]),
                  G=np.hstack([-A, np.zeros((n, 1))]), group=np.full(n, G_SC), sc_pairs=tuple(keys),
                  d_sc_min=0.0)
        ref = ScTickRefresher(b, KIN.model, QI, VI)
        out = ref.refresh(con, q, qd)
        assert ref.n_refreshed == 1 and ref.n_skipped == 0
        assert np.allclose(out.A, con.A, atol=1e-12) and np.allclose(out.h_bar, con.h_bar, atol=1e-12)
