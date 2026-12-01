"""Stage 5 extension (experiment/cbf-reactivity, 2026-11-26): self-collision ċ variants
(F-8-96 / F-8-107), the per-tick self-collision refresh, and the sim-only armature feedforward.

* ``coded`` (default) is bit-identical to the pre-extension row (n̂ᵀ(J̇_a − J̇_b)q̇);
* ``exact`` matches a central second difference of the capsule gap along q(t);
* ``slide_only`` is never optimistic;
* ``evaluate_pairs`` / ``ScTickRefresher`` reproduce the snapshot rows at the snapshot state
  and do not touch the builder's engagement state;
* ``add_rotor_armature`` with zeros leaves M unchanged and otherwise adds exactly the disk.

Real FR3 capsule model (Pinocchio, franka_description); no ROS graph.
"""
import numpy as np
import pinocchio as pin
import pytest

from franka_experiments.utils.cbf_state_rows import (
    FR3_JOINTS, G_SC, SC_CDOT_MODES, build_self_collision_builder)
from franka_experiments.utils.kinematics import CBFKinematics, build_urdf_with_sc
from franka_experiments.utils.sc_tick_refresh import (
    JointStateHistory, ScTickRefresher, predict_state)
from franka_experiments.utils.self_collision import segment_segment_closest

SC_URDF = build_urdf_with_sc(hand=True, safety_distance=0.0)   # live fr3_control.yaml value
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


def _builder(mode='coded', horizon=0.10, max_rows=1):
    return build_self_collision_builder(SC_URDF, KIN.resolve_frame_id, arm_v_ids=VI,
                                        exclude_pairs=EXCL, margin=0.02, horizon=horizon,
                                        max_rows=max_rows, cdot_mode=mode)


def _full(q7, v7=None):
    qf = pin.neutral(KIN.model)
    vf = np.zeros(KIN.model.nv)
    qf[QI] = q7
    if v7 is not None:
        vf[VI] = v7
    return qf, vf


def _gap(b, q7, k):
    qf, vf = _full(q7)
    KIN.update(qf, vf, with_jdot=False)
    b._world_endpoints(KIN)
    i, j = b._pairs[k]
    return segment_segment_closest(b._w1[i], b._w2[i], b._w1[j], b._w2[j])[2]


def _engaged_states(n, seed, mode='coded'):
    """(builder, q, q̇, q̈, row, k) for random states with one engaged pair."""
    rng = np.random.default_rng(seed)
    out = []
    tries = 0
    while len(out) < n and tries < 20000:
        tries += 1
        q = LO + 0.05 * (HI - LO) + rng.random(7) * 0.9 * (HI - LO)
        qd, qdd = rng.uniform(-1, 1, 7), rng.uniform(-3, 3, 7)
        b = _builder(mode)
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        rows = b.build(KIN, vf)
        if rows:
            out.append((b, q, qd, qdd, rows[0], b.last_row_pairs[0]))
    assert len(out) == n
    return out


def _fd_hdd(b, k, q, qd, qdd, dt=1e-4):
    qt = lambda t: q + qd * t + 0.5 * qdd * t * t   # noqa: E731
    return (_gap(b, qt(dt), k) - 2.0 * _gap(b, q, k) + _gap(b, qt(-dt), k)) / dt ** 2


def test_modes_and_default():
    assert SC_CDOT_MODES == ('coded', 'exact', 'slide_only')
    assert _builder().cdot_mode == 'coded'
    with pytest.raises(ValueError):
        _builder('nope')


def test_coded_is_the_material_point_term_bit_for_bit():
    for b, q, qd, _qdd, (a, h, jdq, _lbl), k in _engaged_states(40, 1):
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        i, j = b._pairs[k]
        b._world_endpoints(KIN)
        pa, pb, d = segment_segment_closest(b._w1[i], b._w2[i], b._w1[j], b._w2[j])
        n = (pa - pb) / float(np.linalg.norm(pa - pb))
        Ja, Jad = KIN.point_jacobian(b._fids[i], pa)
        Jb, Jbd = KIN.point_jacobian(b._fids[j], pb)
        assert jdq == float(n @ ((Jad - Jbd) @ vf))
        assert np.array_equal(a, np.ascontiguousarray((n @ (Ja - Jb))[VI]))


def test_exact_matches_second_differences_and_slide_only_is_never_optimistic():
    errs, opt_coded, opt_slide = [], 0, 0
    for seed_mode in range(1):
        states = _engaged_states(150, 7 + seed_mode)
        for b, q, qd, qdd, (a, _h, jdq_coded, _l), k in states:
            hdd = _fd_hdd(b, k, q, qd, qdd)
            qf, vf = _full(q, qd)
            out = {}
            for mode in ('exact', 'slide_only'):
                bm = _builder(mode)
                KIN.update(qf, vf, with_jdot=True)
                rows, pairs, _g = bm.evaluate_pairs(KIN, vf, [k])
                assert pairs == [k]
                out[mode] = float(rows[0][0] @ qdd + rows[0][2])
            errs.append(hdd - out['exact'])
            opt_coded += (hdd - float(a @ qdd + jdq_coded)) < -1e-3
            opt_slide += (hdd - out['slide_only']) < -1e-4
    errs = np.abs(np.array(errs))
    assert np.percentile(errs, 99) < 1e-4 and errs.max() < 5e-3, errs.max()
    assert opt_slide == 0
    assert opt_coded >= 1      # the defect F-8-96 is about exists in this sample


def test_evaluate_pairs_reproduces_build_and_leaves_state_alone():
    b = _builder(horizon=0.10, max_rows=8)
    rng = np.random.default_rng(3)
    for _ in range(2000):
        q = LO + 0.05 * (HI - LO) + rng.random(7) * 0.9 * (HI - LO)
        qd = rng.uniform(-1, 1, 7)
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        rows = b.build(KIN, vf, stamp=None)
        if len(rows) >= 2:
            break
    engaged = set(b._engaged)
    pairs = b.last_row_pairs
    rows2, got, gaps = b.evaluate_pairs(KIN, vf, pairs)
    assert list(got) == list(pairs) and b._engaged == engaged
    for r1, r2 in zip(rows, rows2):
        assert np.array_equal(r1[0], r2[0]) and r1[1] == r2[1] and r1[2] == r2[2]
    assert min(gaps) == pytest.approx(b.last_min_gap)


def test_refresher_at_the_snapshot_state_is_the_identity_and_moves_with_the_state():
    from types import SimpleNamespace
    b = _builder(horizon=0.10, max_rows=8)
    rng = np.random.default_rng(5)
    while True:
        q = LO + 0.05 * (HI - LO) + rng.random(7) * 0.9 * (HI - LO)
        qd = rng.uniform(-1, 1, 7)
        qf, vf = _full(q, qd)
        KIN.update(qf, vf, with_jdot=True)
        rows = b.build(KIN, vf)
        if rows:
            break
    n_sc = len(rows)
    # a snapshot with one unrelated row first, then the sc rows
    A = np.vstack([np.ones(7)] + [r[0] for r in rows])
    h = np.array([0.5] + [r[1] for r in rows])
    c = np.array([0.1] + [r[2] for r in rows])
    G = np.hstack([-A, -np.ones((A.shape[0], 1))])
    grp = np.array([3] + [G_SC] * n_sc)

    class Snap(SimpleNamespace):
        def _replace(self, **kw):
            d = dict(self.__dict__)
            d.update(kw)
            return Snap(**d)

    con = Snap(A=A, h_bar=h, jdot_qdot=c, G=G, group=grp, sc_pairs=b.last_row_pairs,
               d_sc_min=b.last_min_gap)
    ref = ScTickRefresher(b, KIN.model, QI, VI)
    same = ref.refresh(con, q, qd)
    assert np.array_equal(same.A, A) and np.array_equal(same.h_bar, h)
    assert np.array_equal(same.jdot_qdot, c) and np.array_equal(same.G, G)
    moved = ref.refresh(con, q + 0.01, qd)
    assert np.array_equal(moved.A[0], A[0]) and moved.h_bar[0] == h[0]
    assert not np.array_equal(moved.h_bar[1:], h[1:])
    assert np.array_equal(moved.G[1:, :7], -moved.A[1:])
    assert np.array_equal(moved.G[:, 7], G[:, 7])          # slack columns untouched
    assert ref.n_refreshed == 2
    # no pair list (an older snapshot) -> unchanged object
    assert ref.refresh(con._replace(sc_pairs=None), q, qd) is not None


def test_history_and_prediction():
    hist = JointStateHistory(maxlen=5)
    assert hist.at_or_before(1.0) is None
    for t in range(10):
        hist.push(float(t), np.full(7, t), np.zeros(7))
    assert hist.at_or_before(4.5) is None          # older than the bounded history
    assert hist.at_or_before(7.2)[0] == 7.0
    assert hist.at_or_before(100.0)[0] == 9.0
    q, qd = predict_state(np.zeros(7), np.ones(7), np.full(7, 2.0), 0.5)
    assert np.allclose(q, 0.5 + 0.25) and np.allclose(qd, 2.0)


def test_rotor_armature_feedforward():
    from franka_experiments.nodes.qddot_to_torque import add_rotor_armature
    from franka_experiments.utils.kinematics import (
        generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids)
    m0, d0 = load_pinocchio_model(generate_urdf_from_xacro())
    m1, _ = load_pinocchio_model(generate_urdf_from_xacro())
    jids = resolve_arm_joint_ids(m1)
    vi = [m0.joints[j].idx_v for j in jids]
    add_rotor_armature(m1, jids, [0.0] * 7)
    q = pin.neutral(m0)
    q[[m0.joints[j].idx_q for j in jids]] = [0.1, -0.5, 0.2, -2.0, 0.3, 1.5, 0.7]
    M0 = pin.crba(m0, d0, q)
    M1 = pin.crba(m1, m1.createData(), q)
    assert np.array_equal(M0, M1)                       # zeros: untouched
    arm = (0.195, 0.195, 0.195, 0.195, 0.074, 0.074, 0.074)
    add_rotor_armature(m1, jids, arm)
    M2 = pin.crba(m1, m1.createData(), q)
    dM = (M2 - M0)[np.ix_(vi, vi)]
    dM = np.triu(dM) + np.triu(dM, 1).T
    assert dM[6, 6] == pytest.approx(arm[6], abs=1e-12)  # own axis: exactly I_a
    assert np.all(np.diag(dM) >= np.array(arm) - 1e-12)  # upstream joints also see the
    assert np.all(np.linalg.eigvalsh(dM) >= -1e-12)      # transverse I_a/2 (PSD addition)
    assert np.array_equal(pin.computeGeneralizedGravity(m1, m1.createData(), q),
                          pin.computeGeneralizedGravity(m0, d0, q))  # no mass added
