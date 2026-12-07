"""MPC QP of utils/mpc_problem.py: horizon model, cost terms, constraint rows, DAQP solve.

The tests pin the conventions of the module and method docstrings:

- the closed form q_free + G U, qd_free + V U is the step-by-step rollout;
- every cost term is the exact quadratic expansion of what its docstring says;
- every row block means the constraint its docstring says, for any U;
- solve() returns the QP minimiser, keeps the box, and stays right across updates;
- the diagnostics report what the solution did with the human rows, the whole cost and its
  stage and terminal parts, and the multipliers of each row family.

Pure numpy + DAQP, no ROS.
"""

import numpy as np
import pytest

from franka_experiments.utils.constants import NUM_JOINTS
from franka_experiments.utils.mpc_problem import MPCProblem
from franka_experiments.utils.mpc_problem import MPCSettings

INF = 1e20


def _problem(*, q_lim=2.5, qdot_max=2.0, qddot_max=5.0, **settings) -> MPCProblem:
    n = NUM_JOINTS
    return MPCProblem(MPCSettings(**settings), q_min=-q_lim * np.ones(n), q_max=q_lim * np.ones(n),
                      qdot_max=qdot_max * np.ones(n), qddot_max=qddot_max * np.ones(n))


def _state(p: MPCProblem, q0=None, qd0=None, u_prev=None) -> None:
    """What begin_cycle does before building the QP, so each part is tested on its own."""
    n = p.n_joints
    p.q0 = np.zeros(n) if q0 is None else np.asarray(q0, dtype=float)
    p.qd0 = np.zeros(n) if qd0 is None else np.asarray(qd0, dtype=float)
    p.u_prev = np.zeros(n) if u_prev is None else np.asarray(u_prev, dtype=float)
    p.q_free, p.qd_free = p.free_response(p.q0, p.qd0)
    p.H[:] = 0.0
    p.g[:] = 0.0
    p.A[:] = 0.0


def _z(p: MPCProblem, U, s=None) -> np.ndarray:
    return np.concatenate([U, np.zeros(p.ns) if s is None else s])


def _quad(H, g, z) -> float:
    return 0.5 * z @ H @ z + g @ z


def _assert_expansion(p: MPCProblem, H, g, cost, rng) -> None:
    """½zᵀHz + gᵀz equals cost(U) up to a constant, checked on random pairs of U."""
    U0 = rng.normal(size=p.nu)
    for _ in range(3):
        U1 = rng.normal(size=p.nu)
        expected = cost(U1) - cost(U0)
        got = _quad(H, g, _z(p, U1)) - _quad(H, g, _z(p, U0))
        assert got == pytest.approx(expected, rel=1e-9, abs=1e-9)


def _brake_to_stop(p: MPCProblem) -> np.ndarray:
    """Hardest braking that stops every joint and then holds it: q̇ never reverses."""
    U = np.zeros((p.n_steps, p.n_joints))
    qd = p.qd0.copy()
    for k in range(p.n_steps):
        U[k] = -np.clip(qd / p.dt, -p.qddot_max, p.qddot_max)
        qd = qd + p.dt * U[k]
    return U.ravel()


# ── Horizon model ─────────────────────────────────────────────────────────

def test_system_matrices_are_the_exact_double_integrator():
    p = _problem()
    q, qd, u = np.full(7, 0.1), np.full(7, -0.4), np.full(7, 2.0)
    x = p.A_dyn @ np.concatenate([q, qd]) + p.B_dyn @ u
    assert np.allclose(x[:7], q + p.dt * qd + 0.5 * p.dt ** 2 * u)
    assert np.allclose(x[7:], qd + p.dt * u)


def test_closed_form_matches_the_rollout():
    p = _problem()
    rng = np.random.default_rng(0)
    for _ in range(5):
        q0, qd0, U = rng.normal(size=7), rng.normal(size=7), rng.normal(size=p.nu)
        q, qd = p.rollout(q0, qd0, U)
        q_free, qd_free = p.free_response(q0, qd0)
        for k in range(p.n_steps):
            assert np.allclose(q_free[k] + p.G[k] @ U, q[k], atol=1e-12)
            assert np.allclose(qd_free[k] + p.V[k] @ U, qd[k], atol=1e-12)


def test_free_response_is_the_rollout_with_no_input():
    p = _problem()
    q0, qd0 = np.full(7, 0.3), np.full(7, -0.2)
    q, qd = p.rollout(q0, qd0, np.zeros(p.nu))
    q_free, qd_free = p.free_response(q0, qd0)
    assert np.allclose(q_free, q) and np.allclose(qd_free, qd)


def test_shift_plan_drops_the_first_input_and_repeats_the_last():
    p = _problem()
    U = np.arange(p.nu, dtype=float)
    shifted = p.shift_plan(U).reshape(p.n_steps, 7)
    steps = U.reshape(p.n_steps, 7)
    assert p.shift_plan(U).shape == (p.nu,)
    assert np.array_equal(shifted[:-1], steps[1:])
    assert np.array_equal(shifted[-1], steps[-1])


@pytest.mark.parametrize('terminal', ['soft', 'hard', 'none'])
def test_row_blocks_have_fixed_sizes(terminal):
    p = _problem(terminal=terminal)
    n, N, K = 7, p.n_steps, p.n_pairs
    sizes = {name: r.stop - r.start for name, r in p.rows.items()}
    expected = {'u': n * N, 's': K * N, 'q': n * N, 'qd': n * N, 'stop': n * N, 'human': K * N}
    if terminal == 'hard':
        expected['term'] = n
    assert sizes == expected
    assert p.n_rows == sum(expected.values()) == p.A.shape[0]


def test_invalid_settings_are_rejected():
    with pytest.raises(ValueError):
        _problem(terminal='sometimes')
    with pytest.raises(ValueError):
        MPCProblem(MPCSettings(), q_min=np.zeros(5), q_max=np.ones(5),
                   qdot_max=np.ones(5), qddot_max=np.ones(5))


# ── Cost terms ──────────────────────────────────────────────────────────────

@pytest.mark.parametrize('k', [1, 4, 10])
def test_tracking_term_is_the_exact_quadratic_expansion(k):
    p = _problem()
    rng = np.random.default_rng(k)
    _state(p, q0=rng.normal(size=7), qd0=rng.normal(size=7))
    C, r = rng.normal(size=(3, 7)), rng.normal(size=3)
    W = np.diag(rng.uniform(1.0, 5.0, size=3))
    p.add_tracking_term(k, C, r, W)

    def cost(U):
        q, _ = p.rollout(p.q0, p.qd0, U)
        e = C @ q[k - 1] - r
        return e @ W @ e

    assert np.allclose(p.H, p.H.T)
    assert not p.H[p.iS].any() and not p.g[p.iS].any()  # the task never touches the slacks
    _assert_expansion(p, p.H, p.g, cost, rng)


@pytest.mark.parametrize('terminal', ['soft', 'hard', 'none'])
def test_regularisation_is_the_exact_quadratic_expansion(terminal):
    p = _problem(terminal=terminal)
    rng = np.random.default_rng(1)
    _state(p, q0=rng.normal(size=7), qd0=rng.normal(size=7), u_prev=rng.normal(size=7))
    p._add_regularisation()
    cfg = p.cfg

    def cost(U):
        _, qd = p.rollout(p.q0, p.qd0, U)
        u = U.reshape(p.n_steps, 7)
        jerk = np.diff(np.vstack([p.u_prev, u]), axis=0) / p.dt
        J = cfg.w_velocity * np.sum(qd ** 2) + cfg.w_accel * np.sum(u ** 2) + cfg.w_jerk * np.sum(jerk ** 2)
        if terminal == 'soft':
            J += cfg.w_terminal * np.sum(qd[-1] ** 2)
        return J

    _assert_expansion(p, p.H, p.g, cost, rng)
    # Slacks: ρ·1ᵀs + ½σ‖s‖², decoupled from U
    assert np.allclose(p.H[p.iS, p.iS], cfg.slack_quadratic * np.eye(p.ns))
    assert np.allclose(p.g[p.iS], cfg.slack_linear)
    assert not p.H[p.iU, p.iS].any()


def test_hessian_is_positive_definite():
    p = _problem()
    _state(p)
    p._add_regularisation()
    assert np.allclose(p.H, p.H.T)
    assert np.linalg.eigvalsh(p.H).min() > 0.0


# ── Constraint rows ─────────────────────────────────────────────────────────

def test_limit_rows_mean_the_joint_limits():
    p = _problem()
    _state(p, q0=np.full(7, 0.2), qd0=np.full(7, 0.1))
    p._set_limit_rows()
    rng = np.random.default_rng(2)
    U = rng.normal(size=p.nu)
    q, qd = p.rollout(p.q0, p.qd0, U)
    c, m = p.cfg.qdot_scale, p.cfg.joint_margin

    rq, rqd, rs, ru = p.rows['q'], p.rows['qd'], p.rows['s'], p.rows['u']
    # Rows in step-major order: row (k−1)·6 + i is joint i at step k
    assert np.allclose(p.A[rq, p.iU] @ U + p.q_free.ravel(), q.ravel())
    assert np.allclose(p.A[rqd, p.iU] @ U + p.qd_free.ravel(), qd.ravel())
    assert not p.A[rq, p.iS].any() and not p.A[rqd, p.iS].any()
    # Far from the limits the bounds are the plain ones
    assert np.allclose(p.l[rq], np.tile(p.q_min + m, p.n_steps) - p.q_free.ravel())
    assert np.allclose(p.u[rq], np.tile(p.q_max - m, p.n_steps) - p.q_free.ravel())
    assert np.allclose(p.l[rqd], np.tile(-c * p.qdot_max, p.n_steps) - p.qd_free.ravel())
    assert np.allclose(p.u[rqd], np.tile(c * p.qdot_max, p.n_steps) - p.qd_free.ravel())
    # Slacks are non-negative; the q̈ rows are the identity (bounded in solve)
    assert np.allclose(p.A[rs, p.iS], np.eye(p.ns)) and not p.A[rs, p.iU].any()
    assert np.allclose(p.l[rs], 0.0) and np.all(p.u[rs] >= INF)
    assert np.allclose(p.A[ru, p.iU], np.eye(p.nu)) and not p.A[ru, p.iS].any()


@pytest.mark.parametrize('case', ['at_margin_moving_out', 'too_fast', 'beyond_limit'])
def test_braking_to_a_stop_satisfies_the_limit_rows(case):
    """The two traps of _set_limit_rows: from any state, stopping must be feasible."""
    p = _problem()
    c, m = p.cfg.qdot_scale, p.cfg.joint_margin
    q0, qd0 = {
        'at_margin_moving_out': (p.q_max - m, np.full(7, 0.5)),
        'too_fast':             (np.zeros(7), 1.5 * c * p.qdot_max),
        'beyond_limit':         (p.q_max + 0.02, np.zeros(7)),
    }[case]
    _state(p, q0=q0, qd0=qd0)
    p._set_limit_rows()
    z = _z(p, _brake_to_stop(p))
    for name in ('q', 'qd', 'stop'):
        r = p.rows[name]
        Az = p.A[r] @ z
        assert np.all(p.l[r] <= Az + 1e-9) and np.all(Az <= p.u[r] + 1e-9), name


def test_coasting_past_a_limit_breaks_the_limit_rows():
    """mpc/20261112_145008: joint_1 ran 20° past its task limit. Heading for it at 0.7 rad/s with
    0.15 rad of room, coasting crosses it within the horizon although braking stops well inside:
    the rows must forbid coasting (they used to hold with the bound relaxed to the free motion)."""
    p = _problem(qddot_max=6.0)
    m = p.cfg.joint_margin
    q0, qd0 = np.zeros(7), np.zeros(7)
    q0[0], qd0[0] = p.q_min[0] + m + 0.10, -0.7
    _state(p, q0=q0, qd0=qd0)
    p._set_limit_rows()
    r = p.rows['q']
    coast = p.A[r] @ _z(p, np.zeros(p.nu))
    assert np.any(coast < p.l[r] - 1e-9)
    brake = p.A[r] @ _z(p, _brake_to_stop(p))
    assert np.all(p.l[r] <= brake + 1e-9) and np.all(brake <= p.u[r] + 1e-9)
    # Nothing relaxed: braking stops inside, so the rows are the plain limits
    assert np.allclose(p.l[r], np.tile(p.q_min + m, p.n_steps) - p.q_free.ravel())


def test_an_unavoidable_overshoot_is_the_least_possible():
    """Too close and too fast to stop inside: the rows relax to the hardest braking only, so
    the plan brakes at full q̈ from u_0 and goes past by the braking profile's overshoot, no more."""
    p = _problem(qddot_max=5.0)
    m = p.cfg.joint_margin
    q0, qd0 = np.zeros(7), np.zeros(7)
    q0[0], qd0[0] = p.q_min[0] + m + 0.02, -1.4          # stopping distance 0.196 rad, room 0.02
    p.begin_cycle(q0, qd0, np.zeros(7))
    goal = q0.copy()
    goal[0] = p.q_min[0] - 1.0                           # the task pulls it further out
    _track_joint_goal(p, goal)
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    q, qd = p.rollout(q0, qd0, U)
    q_b, _ = p.braking_profile()
    tol = 1e-6
    assert p.first_input(U)[0] == pytest.approx(p.qddot_max[0], abs=tol * 10)
    assert q[:, 0].min() >= q_b[:, 0].min() - tol
    assert q[:, 0].min() == pytest.approx(q_b[:, 0].min(), abs=1e-4)


def _closed_loop_against_a_limit(p, q0, qd0, goal, cycles=120):
    """Receding horizon on the exact double integrator: (every q reached (cycles, 7), final q, q̇)."""
    q, qd, u_prev, U = np.asarray(q0, float), np.asarray(qd0, float), np.zeros(7), np.zeros(p.nu)
    path = []
    for _ in range(cycles):
        p.begin_cycle(q, qd, u_prev)
        _track_joint_goal(p, goal)
        U = p.solve(p.shift_plan(U))
        assert U is not None
        u_prev = p.first_input(U)
        x = p.A_dyn @ np.concatenate([q, qd]) + p.B_dyn @ u_prev
        q, qd = x[:7], x[7:]
        path.append(q.copy())
    return np.array(path), q, qd


@pytest.mark.parametrize('branches,trust', [(1, 0.0), (3, 0.0), (1, 1.0)])
def test_closed_loop_never_crosses_a_limit_at_full_speed(branches, trust):
    """The task pulls every joint 1 rad past a limit while it already runs at the speed cap toward it:
    the arm stops inside the limits (margin included) and stays there, cycle after cycle."""
    p = _problem(n_branches=branches, trust_region=trust)
    m, v = p.cfg.joint_margin, p.cfg.qdot_scale * p.qdot_max
    sign = np.array([-1, 1, -1, 1, -1, 1, -1], dtype=float)
    limit = np.where(sign < 0, p.q_min + m, p.q_max - m)
    q0 = limit - sign * 0.6                     # 0.6 rad away, stopping distance 0.196 rad
    path, _, _ = _closed_loop_against_a_limit(p, q0, sign * v, limit + sign * 1.0)
    assert np.all(path >= p.q_min + m - 1e-6) and np.all(path <= p.q_max - m + 1e-6)
    assert np.allclose(path[-1], limit, atol=2e-2)   # it ends at the limit, not short of it


def test_closed_loop_holds_the_limits_against_random_targets():
    """Fuzz: random targets inside and outside the limits, switched every 0.5 s, from random states
    inside them: no joint ever crosses q_min + margin or q_max − margin."""
    rng = np.random.default_rng(7)
    p = _problem(q_lim=1.0, qddot_max=4.0)
    m, v = p.cfg.joint_margin, p.cfg.qdot_scale * p.qdot_max
    for _ in range(4):
        q = rng.uniform(-0.3, 0.3, 7)
        qd = rng.uniform(-0.5, 0.5, 7) * v
        for _ in range(8):
            goal = rng.uniform(-2.5, 2.5, 7)
            path, q, qd = _closed_loop_against_a_limit(p, q, qd, goal, cycles=10)
            assert np.all(path >= p.q_min + m - 1e-6) and np.all(path <= p.q_max - m + 1e-6)


def test_terminal_row_is_the_stop():
    p = _problem(terminal='hard')
    qd0 = np.linspace(-0.5, 0.5, 7)
    _state(p, qd0=qd0)
    p._set_limit_rows()
    rt = p.rows['term']
    assert np.allclose(p.l[rt], p.u[rt])
    stop = np.tile(-qd0 / (p.n_steps * p.dt), p.n_steps)  # constant deceleration to rest at N
    assert np.allclose(p.A[rt, p.iU] @ stop, p.l[rt])
    U = np.random.default_rng(3).normal(size=p.nu)
    _, qd = p.rollout(p.q0, p.qd0, U)
    assert np.allclose(p.A[rt, p.iU] @ U - p.l[rt], qd[-1])  # residual = q̇_N


def test_human_rows_start_inert():
    p = _problem()
    _state(p)
    p._reset_human_rows()
    rh = p.rows['human']
    assert not p.A[rh, p.iU].any()
    assert np.allclose(p.A[rh, p.iS], np.eye(p.ns))  # row (k−1)·K + j ↔ slack (k−1)·K + j
    assert np.all(p.l[rh] <= -INF) and np.all(p.u[rh] >= INF)


@pytest.mark.parametrize('lookahead', [0.0, 0.42])
def test_human_row_is_the_linearised_distance(lookahead):
    """'human': d̄ + a·(q_k − q̄) + s ≥ d_safe + δ + m. With T = human_lookahead_s > 0 a
    'lookahead' row per pair adds T·a·q̇_k on the same slack."""
    p = _problem(human_lookahead_s=lookahead)
    assert ('lookahead' in p.rows) == (lookahead > 0)
    rng = np.random.default_rng(4)
    _state(p, q0=rng.normal(size=7), qd0=rng.normal(size=7))
    p._reset_human_rows()
    k = 3
    a = rng.normal(size=(2, 7))
    d_bar, margin, q_bar = np.array([0.30, 0.25]), np.array([0.02, 0.05]), rng.normal(size=7)
    p.set_human_rows(k, a, d_bar, margin, q_bar)

    K = p.n_pairs
    for block, t in (('human', 0.0), ('lookahead', lookahead)):
        if block not in p.rows:
            continue
        rh = p.rows[block]
        for j in range(2):
            idx = (k - 1) * K + j
            row = rh.start + idx
            ratios = []          # the row's value over the constraint's, for random U and s
            for _ in range(3):
                U, s = rng.normal(size=p.nu), rng.uniform(0.0, 0.1, size=p.ns)
                q, qd = p.rollout(p.q0, p.qd0, U)
                lhs = d_bar[j] + a[j] @ (q[k - 1] - q_bar) + t * a[j] @ qd[k - 1] + s[idx]
                ratios.append((p.A[row] @ _z(p, U, s) - p.l[row]) / (lhs - (p.cfg.d_safe + p.cfg.delta + margin[j])))
            assert ratios[0] > 0.0 and np.allclose(ratios, ratios[0])
            assert p.u[row] >= INF
        # The unused rows of step k and every other step stay inert
        used = {rh.start + (k - 1) * K + j for j in range(2)}
        for row in set(range(rh.start, rh.stop)) - used:
            assert not p.A[row, p.iU].any() and p.l[row] <= -INF
    # The next cycle starts inert again
    p._reset_human_rows()
    for block in p.human_blocks:
        assert not p.A[p.rows[block], p.iU].any() and np.all(p.l[p.rows[block]] <= -INF)


def test_the_lookahead_slows_the_approach_and_never_loosens():
    """A task pulling joint 1 onto a row at q_k[0] ≥ −0.05 for every k: the position row
    alone lets the joint arrive fast; with the lookahead it arrives slowly, and both
    conditions hold on every step."""
    def solve(lookahead):
        p = _problem(human_lookahead_s=lookahead)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        goal = np.zeros(7)
        goal[0] = -0.3
        _track_joint_goal(p, goal)
        a = np.zeros((1, 7))
        a[0, 0] = 1.0
        for k in range(1, p.n_steps + 1):
            p.set_human_rows(k, a, np.array([p.cfg.d_safe + p.cfg.delta + 0.05]), np.zeros(1), np.zeros(7))
        U = p.solve(np.zeros(p.nu))
        assert U is not None and p.diag.max_slack < 1e-3
        return p.rollout(np.zeros(7), np.zeros(7), U)

    q0, qd0 = solve(0.0)
    q1, qd1 = solve(0.42)
    assert np.all(q0[:, 0] >= -0.05 - 2e-3) and np.all(q1[:, 0] >= -0.05 - 2e-3)
    assert np.all(q1[:, 0] + 0.42 * qd1[:, 0] >= -0.05 - 2e-3)
    assert np.min(qd1[:, 0]) > np.min(qd0[:, 0]) + 0.05     # a slower approach


def _push_problem(w_push):
    return _problem(w_push=w_push, push_band=0.08, trust_region=0.0)


def test_the_push_term_is_the_band_penalty():
    """A pair 3 cm inside the band adds exactly w_push·‖a G_k U − c‖², c = band − d̄ + a·(q̄_k − q_free,k)."""
    k, a = 4, np.array([[0.3, -0.2, 0.5, 0.1, 0.0, 0.4, -0.1]])
    q0, qd0, q_bar = np.full(7, 0.1), np.full(7, 0.2), np.full(7, 0.15)
    built = []
    for w in (0.0, 1000.0):
        p = _push_problem(w)
        p.begin_cycle(q0, qd0, np.zeros(7))
        band = p.cfg.d_safe + p.cfg.delta + 0.01 + p.cfg.push_band
        p.set_human_rows(k, a, np.array([band - 0.03]), np.array([0.01]), q_bar)
        built.append((p.H.copy(), p.g.copy(), p))
    (H0, g0, _), (H1, g1, p) = built
    M = a @ p.G[k - 1][:, :7 * k]
    c = 0.03 + a @ (q_bar - p.q_free[k - 1])
    cols = p.inputs[0, :k].ravel()
    dH, dg = np.zeros_like(H0), np.zeros_like(g0)
    dH[np.ix_(cols, cols)] = 2.0 * 1000.0 * M.T @ M
    dg[cols] = -2.0 * 1000.0 * (M.T @ c)
    assert np.allclose(H1 - H0, dH) and np.allclose(g1 - g0, dg)


def test_a_pair_outside_the_band_adds_no_push():
    a = np.array([[1.0, 0, 0, 0, 0, 0, 0]])
    built = []
    for w in (0.0, 1000.0):
        p = _push_problem(w)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        band = p.cfg.d_safe + p.cfg.delta + p.cfg.push_band
        p.set_human_rows(3, a, np.array([band + 0.01]), np.zeros(1), np.zeros(7))
        built.append((p.H.copy(), p.g.copy()))
    assert np.array_equal(built[0][0], built[1][0]) and np.array_equal(built[0][1], built[1][1])


@pytest.mark.parametrize('speed_s, rate, pushed', [(0.0, -0.5, False), (0.2, -0.5, True), (0.2, +0.5, False),
                                                    (0.2, -0.05, False)])
def test_a_closing_pair_pushes_from_a_wider_band(speed_s, rate, pushed):
    """push_speed_s: the band grows by push_speed_s·(closing speed) (−d_rate > 0 only): a pair 5 cm outside push_band
    closing at 0.5 m/s is pushed with 0.2 s (band +10 cm), not when receding, nor at 0.05 m/s (+1 cm)."""
    a = np.array([[1.0, 0, 0, 0, 0, 0, 0]])
    built = []
    for w in (0.0, 1000.0):
        p = _problem(w_push=w, push_band=0.08, trust_region=0.0,
                     push_speed_s=speed_s)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        band = p.cfg.d_safe + p.cfg.delta + p.cfg.push_band
        p.set_human_rows(3, a, np.array([band + 0.05]), np.zeros(1), np.zeros(7), d_rate=[rate])
        built.append(p.H.copy())
    assert (not np.array_equal(built[0], built[1])) == pushed


def test_pairs_left_out_of_the_push_add_none():
    """push=False (a depth point, its distance has the blind band in it) keeps the row and drops the push term."""
    a = np.array([[0.3, -0.2, 0.5, 0.1, 0.0, 0.4, -0.1], [1.0, 0, 0, 0, 0, 0, 0]])
    built = []
    for w, push in ((0.0, None), (1000.0, [False, False]), (1000.0, None)):
        p = _push_problem(w)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        band = p.cfg.d_safe + p.cfg.delta + p.cfg.push_band
        p.set_human_rows(3, a, np.array([band - 0.03, band - 0.05]), np.zeros(2), np.zeros(7), push=push)
        built.append((p.H.copy(), p.g.copy(), p.l.copy()))
    assert np.array_equal(built[0][0], built[1][0]) and np.array_equal(built[0][1], built[1][1])
    assert not np.array_equal(built[0][0], built[2][0])
    assert np.array_equal(built[0][2], built[1][2])            # the rows themselves unchanged


def test_depth_points_push_on_their_own_band():
    """push=False pairs (depth points) push on push_band_depth with w_push_depth: a pair inside it gets the
    band penalty with that band, a pair inside push_band but outside push_band_depth gets nothing."""
    k, a = 3, np.array([[0.3, -0.2, 0.5, 0.1, 0.0, 0.4, -0.1]])
    hard = lambda p: p.cfg.d_safe + p.cfg.delta
    def build(w, d_above_row, band_depth):
        p = _problem(w_push=1000.0, push_band=0.08,
                     push_band_depth=band_depth, w_push_depth=w, trust_region=0.0)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        p.set_human_rows(k, a, np.array([hard(p) + d_above_row]), np.zeros(1), np.zeros(7), push=[False])
        return p
    off = build(0.0, 0.01, 0.03)
    inside = build(1000.0, 0.01, 0.03)                   # 1 cm above the row, band 3 cm: 2 cm in
    M = a @ inside.G[k - 1][:, :7 * k]
    c = 0.02 - a @ inside.q_free[k - 1]
    cols = inside.inputs[0, :k].ravel()
    dH = np.zeros_like(off.H); dH[np.ix_(cols, cols)] = 2.0 * 1000.0 * M.T @ M
    assert np.allclose(inside.H - off.H, dH)
    outside = build(1000.0, 0.05, 0.03)                  # inside push_band (8 cm), outside 3 cm
    assert np.array_equal(outside.H, off.H) and np.array_equal(outside.g, off.g)
    none = build(1000.0, 0.01, 0.0)                      # push_band_depth 0: no push on depth points
    assert np.array_equal(none.H, off.H)


def test_depth_damping_is_zero_at_rest_and_ramps_in():
    """w_depth_damping adds w·ρ·‖a V_k U + a qd_free,k‖²: with the robot at rest no gradient (it moves no
    equilibrium), with the robot moving one; ρ ramps from the band's edge to the row."""
    k, a = 3, np.array([[0.3, -0.2, 0.5, 0.1, 0.0, 0.4, -0.1]])
    def build(w, qd0, d_above_row):
        p = _problem(push_band_depth=0.04, w_depth_damping=w,
                     trust_region=0.0)
        p.begin_cycle(np.zeros(7), qd0, np.zeros(7))
        p.set_human_rows(k, a, np.array([p.cfg.d_safe + p.cfg.delta + d_above_row]), np.zeros(1), np.zeros(7),
                         push=[False])
        return p
    rest0, rest = build(0.0, np.zeros(7), 0.01), build(500.0, np.zeros(7), 0.01)
    assert np.array_equal(rest.g, rest0.g) and not np.array_equal(rest.H, rest0.H)
    moving0, moving = build(0.0, np.full(7, 0.2), 0.01), build(500.0, np.full(7, 0.2), 0.01)
    assert not np.array_equal(moving.g, moving0.g)
    M = a @ moving.V[k - 1][:, :7 * k]
    cols = moving.inputs[0, :k].ravel()
    dH = np.zeros_like(moving.H); dH[np.ix_(cols, cols)] = 2.0 * 500.0 * 0.75 * M.T @ M   # ρ = (4-1)/4
    assert np.allclose(moving.H - moving0.H, dH)
    edge = build(500.0, np.full(7, 0.2), 0.05)                                            # outside the band
    assert np.array_equal(edge.H, moving0.H)


def test_workspace_and_self_collision_slacks_have_their_own_price():
    """slack_scale_ws / slack_scale_sc multiply the slack price of the box and self-collision columns only."""
    kw = dict(workspace_rows=True, sc_rows=2, trust_region=0.0)
    base, scaled = _problem(**kw), _problem(**kw, slack_scale_ws=10.0, slack_scale_sc=5.0)
    for p in (base, scaled):
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    ws = np.arange(scaled.is_ws, scaled.is_ws + len(scaled.nodes))
    sc = np.arange(scaled.is_sc, scaled.is_sc + len(scaled.nodes))
    assert np.allclose(scaled.g[ws], 10.0 * base.g[ws]) and np.allclose(scaled.g[sc], 5.0 * base.g[sc])
    other = np.setdiff1d(np.arange(scaled.nu, scaled.nz), np.concatenate((ws, sc)))
    assert np.array_equal(scaled.g[other], base.g[other])
    assert np.allclose(np.diag(scaled.H)[ws], 10.0 * np.diag(base.H)[ws])


def test_the_push_moves_away_before_the_row_binds():
    """The task holds joint 1 where it is, a person 4 cm inside the band: without the push the
    plan stays (the hard row is not binding), with it the plan already moves away, and gently."""
    def plan(w):
        p = _push_problem(w)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        _track_joint_goal(p, np.zeros(7))
        a = np.zeros((1, 7))
        a[0, 0] = 1.0
        band = p.cfg.d_safe + p.cfg.delta + p.cfg.push_band
        for k in range(1, p.n_steps + 1):
            p.set_human_rows(k, a, np.array([band - 0.04]), np.zeros(1), np.zeros(7))
        U = p.solve(np.zeros(p.nu))
        assert U is not None and p.diag.max_slack < 1e-3 and p.diag.human_binding == 0
        return p.rollout(np.zeros(7), np.zeros(7), U)[0][:, 0], U
    q_off, _ = plan(0.0)
    q_on, U_on = plan(1000.0)
    assert np.max(np.abs(q_off)) < 1e-3
    assert q_on[-1] > 0.005                          # moving away, toward the edge of the band
    assert q_on[-1] < 0.04                           # but not past it: against the task, a share of it
    assert np.max(np.abs(U_on)) < 5.0                # no burst


# ── Solve ───────────────────────────────────────────────────────────────────

def _track_joint_goal(p: MPCProblem, goal, weight=1000.0) -> None:
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, np.eye(7), goal, weight * np.eye(7))


def test_solve_returns_the_qp_minimiser_when_nothing_binds():
    p = _problem(q_lim=10.0, qdot_max=10.0, qddot_max=100.0, trust_region=0.0)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _track_joint_goal(p, np.full(7, 0.05))
    U = p.solve(np.zeros(p.nu))
    assert U is not None and U.shape == (p.nu,)
    assert p.status and np.isfinite(p.solve_time_ms)
    U_star = -np.linalg.solve(p.H[p.iU, p.iU], p.g[p.iU])  # slacks sit at 0 (ρ > 0, s ≥ 0)
    assert np.allclose(U, U_star, atol=1e-2 * max(1.0, np.abs(U_star).max()))


def test_solve_keeps_the_acceleration_box_and_the_trust_region():
    p = _problem(qddot_max=1.0, trust_region=0.3)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _track_joint_goal(p, np.full(7, 1.0))  # far goal: unconstrained q̈ would be large
    U_bar = np.full(p.nu, 0.2)
    U = p.solve(U_bar)
    assert U is not None
    assert np.all(np.abs(U) <= 1.0 + 1e-3)
    assert np.all(np.abs(U - U_bar) <= 0.3 + 1e-3)


def test_a_human_row_holds_in_the_solution():
    p = _problem(trust_region=0.0)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    goal = np.zeros(7)
    goal[0] = -0.1                   # the task pulls joint 1 negative...
    _track_joint_goal(p, goal)
    a = np.zeros((1, 7))
    a[0, 0] = 1.0                    # ...the human row wants q_N[0] ≥ 0
    d_bar = np.array([p.cfg.d_safe + p.cfg.delta])
    p.set_human_rows(p.n_steps, a, d_bar, np.zeros(1), np.zeros(7))
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    q, _ = p.rollout(np.zeros(7), np.zeros(7), U)
    assert q[-1, 0] >= -2e-3
    # The diagnostics see one row in use, at its bound, held without slack
    d = p.diag
    assert d.solved and d.iterations > 0 and np.isfinite(d.cost)
    assert d.human_rows == 1 and d.human_binding == 1
    assert d.human_clearance == pytest.approx(0.0, abs=2e-3)
    assert d.max_slack < 1e-3


def test_the_diagnostics_measure_the_continuity_of_the_plan():
    """input_step = |u_0 − u_prev|∞ and plan_change = |U − Ū|∞, the latter within the trust region."""
    p = _problem(qddot_max=5.0, trust_region=0.3)
    u_prev = np.full(7, 0.1)
    p.begin_cycle(np.zeros(7), np.zeros(7), u_prev)
    _track_joint_goal(p, np.full(7, 0.5))
    U_bar = np.full(p.nu, 0.2)
    U = p.solve(U_bar)
    assert U is not None
    assert p.diag.input_step == pytest.approx(np.abs(U[:7] - u_prev).max())
    assert p.diag.plan_change == pytest.approx(np.abs(U - U_bar).max())
    assert p.diag.plan_change <= 0.3 + 1e-3
    # One branch: the executed plan is the whole plan
    assert p.diag.plan_change_lead == pytest.approx(p.diag.plan_change)
    assert p.diag.plan_change_head <= p.diag.plan_change_lead + 1e-12


def test_plan_change_on_the_lead_branch_ignores_the_other_branches():
    p = _branched(M=2, k_b=2, qddot_max=5.0)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7), [0.7, 0.3])
    _track_joint_goal(p, np.full(7, 0.5))
    U_bar = np.zeros(p.nu)
    U_bar[p.inputs[1, 2:].ravel()] = 4.0      # branch 1's own inputs far from the plan
    U = p.solve(U_bar)
    assert U is not None
    change = np.abs(U - U_bar)
    assert p.diag.plan_change == pytest.approx(change.max())
    assert p.diag.plan_change_lead == pytest.approx(change[p.inputs[0].ravel()].max())
    assert p.diag.plan_change_head == pytest.approx(change[p.inputs[0, :2].ravel()].max())
    assert p.diag.plan_change_lead < p.diag.plan_change


def _workspace_plan(set_rows=True):
    """A task pulling joint 1 to −0.3 with a tool point whose z is 0.25 + q_k[0]: the floor (0.20) wants
    q_k[0] ≥ −0.05 at every node."""
    p = _problem(workspace_rows=True, workspace_points=1, trust_region=0.0)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    goal = np.zeros(7)
    goal[0] = -0.3
    _track_joint_goal(p, goal)
    J = np.zeros((1, 3, 7))
    J[0, 2, 0] = 1.0
    if set_rows:
        for k in range(1, p.n_steps + 1):
            p.set_workspace_rows(k, [[0.4, 0.0, 0.25]], J, np.zeros(7))
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    return p, p.rollout(np.zeros(7), np.zeros(7), U)[0][:, 0]


def test_the_workspace_floor_holds_in_the_solution():
    p, q = _workspace_plan()
    assert 'ws' in p.rows and p.rows['ws'].stop - p.rows['ws'].start == 3 * p.n_steps
    assert np.all(q >= -0.05 - 2e-3) and q[-1] < -0.04          # down to the floor, not past it
    assert p.diag.max_slack < 1e-3


def test_workspace_rows_left_unset_are_inert():
    _, q = _workspace_plan(set_rows=False)
    assert q[-1] < -0.1                                          # nothing holds the joint back


def test_the_reach_row_is_the_linearised_radius():
    """A point at (0.6, 0.8, z): r̄ = 1, g = 0.6 J_x + 0.8 J_y; the row is −g·q_k ≥ −reach_max + r̄ − g q̄."""
    p = _problem(workspace_rows=True, workspace_points=1)
    _state(p)
    p._reset_workspace_rows()
    J = np.zeros((1, 3, 7))
    J[0, 0, 0], J[0, 1, 1] = 1.0, 1.0
    p.set_workspace_rows(3, [[0.6, 0.8, 0.4]], J, np.zeros(7))
    node = p.node_index[(3, 0)]
    row = p.rows['ws'].start + p.n_ws * node + 2
    c = -np.array([0.6, 0.8, 0, 0, 0, 0, 0])
    scale = 1.0 / np.linalg.norm(c @ p.G[2][:, :21])
    assert np.allclose(p.A[row, p.inputs[0, :3].ravel()], scale * (c @ p.G[2][:, :21]))
    assert p.l[row] == pytest.approx(scale * (-p.cfg.workspace_reach_max + 1.0))


def test_the_slew_rows_hold_the_step_of_the_command():
    """A far goal wants a large first q̈: with slew_max the step from u_prev stays within slew_max·dt
    (the slew slack is cheap only relative to safety, not to the task), without it it does not."""
    def first(slew):
        p = _problem(qddot_max=10.0, slew_max=slew, slack_slew=1e4, trust_region=0.0)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        _track_joint_goal(p, np.full(7, 0.3))
        U = p.solve(np.zeros(p.nu))
        assert U is not None
        return p, np.abs(U[:7]).max()
    p, step = first(20.0)
    assert 'slew' in p.rows and p.n_slew == 7 and step <= 20.0 * p.dt + 1e-3
    assert p.diag.max_slack < 1e-6                 # the slew slacks are not counted as safety slack
    _, free = first(0.0)
    assert free > 3.0 * 20.0 * p.dt


def test_a_safety_row_still_holds_under_the_slew():
    """A human row 2 cm in at step 5: the QP is solved and the row holds (the later inputs, outside the slew rows,
    carry the dodge), while the first step stays within slew_max·dt."""
    p = _problem(qddot_max=10.0, slew_max=10.0, slack_linear=1e4, trust_region=0.0)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    a = np.zeros((1, 7))
    a[0, 0] = 1.0
    need = p.cfg.d_safe + p.cfg.delta
    p.set_human_rows(5, a, np.array([need - 0.02]), np.zeros(1), np.zeros(7))
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    q, _ = p.rollout(np.zeros(7), np.zeros(7), U)
    assert q[4, 0] >= 0.02 - 2e-3 and p.diag.max_slack < 2e-3
    assert abs(U[0]) <= 10.0 * p.dt + 0.05


def test_a_self_collision_row_holds_in_the_solution():
    """A pair whose gap is 0.05 + q_k[0]: the task pulls joint 1 to −0.3, the row (gap ≥ sc_margin 0.02) stops it
    at −0.03 at every node, without slack."""
    p = _problem(sc_rows=2, trust_region=0.0)
    assert 'sc' in p.rows and p.rows['sc'].stop - p.rows['sc'].start == 2 * p.n_steps
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    goal = np.zeros(7)
    goal[0] = -0.3
    _track_joint_goal(p, goal)
    a = np.zeros((1, 7))
    a[0, 0] = 1.0
    for k in range(1, p.n_steps + 1):
        p.set_sc_rows(k, a, [0.05], np.zeros(7))
    U = p.solve(np.zeros(p.nu))
    assert U is not None and p.diag.max_slack < 2e-3     # default slack price 1e3 against a strong pull
    q = p.rollout(np.zeros(7), np.zeros(7), U)[0][:, 0]
    assert np.all(q >= -0.03 - 3e-3) and q[-1] < -0.02


def test_a_singularity_row_holds_in_the_solution():
    """m = 0.08 + q_k[0] near q̄ = 0 (3/12/2026): the task pulls joint 1 to −0.3, the row (m ≥ 0.05) stops it at
    −0.03 at every node, without slack; the wrist row of the same node (joint_5 ≥ −1) does not bind."""
    p = _problem(sing_rows=True, trust_region=0.0)
    assert p.rows['sing'].stop - p.rows['sing'].start == 2 * p.n_steps
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    goal = np.zeros(7)
    goal[0] = -0.3
    _track_joint_goal(p, goal)
    g = np.zeros(7)
    g[0] = 1.0
    for k in range(1, p.n_steps + 1):
        p.set_sing_row(k, 0, g, 0.08, 0.05, np.zeros(7))
        p.set_sing_row(k, 1, np.eye(7)[4], 0.0, -1.0, np.zeros(7))
    assert p.sing_in_use == 2 * p.n_steps
    U = p.solve(np.zeros(p.nu))
    assert U is not None and p.diag.max_slack < 2e-3
    q = p.rollout(np.zeros(7), np.zeros(7), U)[0][:, 0]
    assert np.all(q >= -0.03 - 3e-3) and q[-1] < -0.02


def test_singularity_rows_off_leave_the_layout_alone():
    """sing_rows False: no block, no slack column, the QP of before (3/12/2026)."""
    off, on = _problem(), _problem(sing_rows=True)
    assert 'sing' not in off.rows and off.n_sing == 0
    assert on.nz == off.nz + len(on.nodes) and on.n_rows == off.n_rows + 3 * len(on.nodes)   # 2 rows + slack ≥ 0
    with pytest.raises(ValueError):
        off.set_sing_row(1, 0, np.ones(7), 0.1, 0.05, np.zeros(7))


def test_unset_singularity_rows_are_inert():
    """A cycle that sets no singularity row solves as without the block (rows −inf, slack 0)."""
    goal = np.full(7, 0.2)
    res = []
    for settings in ({}, {'sing_rows': True}):
        p = _problem(**settings)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        _track_joint_goal(p, goal)
        U = p.solve(np.zeros(p.nu))
        res.append(U[:p.nu] if U is not None else None)
    assert res[0] is not None and res[1] is not None
    assert np.allclose(res[0], res[1], atol=1e-6)


@pytest.mark.parametrize('terminal', ['soft', 'none'])
def test_cost_constant_stage_and_terminal_terms_add_up(terminal):
    """½zᵀHz + gᵀz + cost_constant is the whole cost (not up to a constant); the kept stage
    terms are step 1's share of it (q_1, q̇_1, u_0, u_0 − u_prev), the terminal ones w_terminal‖q̇_N‖²."""
    p = _problem(terminal=terminal)
    rng = np.random.default_rng(3)
    q0, qd0, u_prev, goal = (rng.normal(size=7) for _ in range(4))
    p.begin_cycle(q0, qd0, u_prev)
    _track_joint_goal(p, goal, weight=100.0)
    cfg = p.cfg
    for _ in range(3):
        U = rng.normal(size=p.nu)
        q, qd = p.rollout(q0, qd0, U)
        u = U.reshape(p.n_steps, 7)
        jerk = np.diff(np.vstack([u_prev, u]), axis=0) / p.dt
        terminal_cost = cfg.w_terminal * np.sum(qd[-1] ** 2) if terminal == 'soft' else 0.0
        full = (100.0 * np.sum((q - goal) ** 2) + cfg.w_velocity * np.sum(qd ** 2) + terminal_cost
                + cfg.w_accel * np.sum(u ** 2) + cfg.w_jerk * np.sum(jerk ** 2))
        stage = (100.0 * np.sum((q[0] - goal) ** 2) + cfg.w_velocity * np.sum(qd[0] ** 2)
                 + cfg.w_accel * np.sum(u[0] ** 2) + cfg.w_jerk * np.sum(jerk[0] ** 2))
        assert _quad(p.H, p.g, _z(p, U)) + p.cost_constant == pytest.approx(full, rel=1e-9)
        assert p._terms_cost(p._stage_terms, U) == pytest.approx(stage, rel=1e-9)
        assert p._terms_cost(p._terminal_terms, U) == pytest.approx(terminal_cost, rel=1e-9, abs=1e-12)


def test_diagnostics_report_the_cost_parts_at_the_solution():
    p = _problem(q_lim=10.0, qdot_max=10.0, qddot_max=100.0)
    rng = np.random.default_rng(4)
    q0, qd0, u_prev = 0.1 * rng.normal(size=7), 0.2 * rng.normal(size=7), rng.normal(size=7)
    p.begin_cycle(q0, qd0, u_prev)
    _track_joint_goal(p, 0.2 * rng.normal(size=7))
    U = p.solve(np.zeros(p.nu))
    d = p.diag
    assert U is not None
    assert d.cost_full == pytest.approx(d.cost + p.cost_constant) and d.cost_full >= 0.0
    # Without human rows the slacks sit at 0
    assert d.stage_cost == pytest.approx(p._terms_cost(p._stage_terms, U), abs=1e-2)
    assert d.terminal_cost == pytest.approx(p._terms_cost(p._terminal_terms, U))
    assert 0.0 < d.stage_cost < d.cost_full and 0.0 <= d.terminal_cost < d.cost_full
    # Nothing binds: every multiplier is 0
    assert max(d.lambda_human, d.lambda_accel, d.lambda_position, d.lambda_velocity) < 1e-2


@pytest.mark.parametrize('rho, lookahead', [(1e3, 0.0), (1e4, 0.0), (1e4, 0.42)])
def test_multipliers_of_a_held_and_of_a_slackened_human_row(rho, lookahead):
    """KKT of a slack (s ≥ 0, cost ρs + ½σs²): a row held without slack has λ < ρ, a row that
    needs slack has λ = ρ + σs (with the lookahead, the two rows of the pair together).
    λ is the unscaled multiplier, in cost per metre."""
    def solve(need, qddot_max):
        # The task pulls joint 1 to −0.1; the row wants q_N[0] ≥ need
        p = _problem(qddot_max=qddot_max, slack_linear=rho, human_lookahead_s=lookahead)
        p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
        goal = np.zeros(7)
        goal[0] = -0.1
        _track_joint_goal(p, goal)
        a = np.zeros((1, 7))
        a[0, 0] = 1.0
        d_bar = np.array([p.cfg.d_safe + p.cfg.delta - need])
        p.set_human_rows(p.n_steps, a, d_bar, np.zeros(1), np.zeros(7))
        assert p.solve(np.zeros(p.nu)) is not None
        return p.cfg, p.diag

    cfg, held = solve(0.0, 5.0)
    assert held.max_slack < 1e-3 and held.human_binding == 1
    assert 10.0 < held.lambda_human < cfg.slack_linear
    assert held.lambda_position < 1e-2 and held.lambda_velocity < 1e-2   # limits far away
    # 0.5 rad is out of reach in 0.5 s with |q̈| ≤ 1: the row leans on its slack, q̈ on its box
    cfg, pushed = solve(0.5, 1.0)
    assert pushed.max_slack > 0.1 and pushed.lambda_accel > 1.0
    assert pushed.lambda_human == pytest.approx(cfg.slack_linear + cfg.slack_quadratic * pushed.max_slack,
                                                rel=1e-2)


def test_an_infeasible_cycle_returns_none_and_says_so():
    # The limit rows are feasible from any state by construction (relaxed to the hardest braking,
    # which the trust region keeps too), so force one: q_1 of joint 1 one radian up in one step
    p = _problem(terminal='hard', trust_region=0.1)
    p.begin_cycle(np.zeros(7), np.full(7, 1.0), np.zeros(7))
    p.l[p.rows['q'].start] = 1.0
    assert p.solve(np.zeros(p.nu)) is None
    assert not p.diag.solved and p.diag.status
    assert np.isnan(p.diag.cost_full) and np.isnan(p.diag.lambda_human)


def test_second_cycle_matches_a_fresh_problem():
    """A persistent problem (fixed row layout, values updated) solves the second cycle as a fresh one."""
    q0, qd0 = np.full(7, 0.1), np.full(7, -0.05)
    a = np.zeros((1, 7))
    a[0, 2] = 1.0                    # the row wants q_5[2] ≥ q0[2], the second goal pulls it down

    def cycle(p, goal, with_human):
        p.begin_cycle(q0, qd0, np.zeros(7))
        _track_joint_goal(p, goal)
        if with_human:
            d_bar = np.array([p.cfg.d_safe + p.cfg.delta])
            p.set_human_rows(5, a, d_bar, np.zeros(1), q0)
        return p.solve(np.zeros(p.nu))

    persistent = _problem(trust_region=0.0)
    cycle(persistent, np.full(7, 0.15), with_human=False)
    second = cycle(persistent, np.full(7, 0.05), with_human=True)
    fresh = cycle(_problem(trust_region=0.0), np.full(7, 0.05), with_human=True)
    assert second is not None and fresh is not None
    # Same optimum; a broken row layout is off by far more
    assert np.allclose(second, fresh, atol=2e-2 * max(1.0, np.abs(fresh).max()))


def test_closed_loop_reaches_a_joint_goal_and_stops():
    p = _problem()
    goal = np.linspace(-0.3, 0.3, 7)
    q, qd, u_prev = np.zeros(7), np.zeros(7), np.zeros(7)
    U = np.zeros(p.nu)
    for _ in range(100):             # 5 s at dt = 0.05
        p.begin_cycle(q, qd, u_prev)
        _track_joint_goal(p, goal)
        U = p.solve(p.shift_plan(U))
        assert U is not None
        u_prev = p.first_input(U)
        x = p.A_dyn @ np.concatenate([q, qd]) + p.B_dyn @ u_prev
        q, qd = x[:7], x[7:]
    assert np.allclose(q, goal, atol=1e-2)
    assert np.allclose(qd, 0.0, atol=1e-2)


def test_mpc_yaml_sets_every_setting():
    """config/mpc.yaml is what mpc_commander loads: every MPCSettings field, valid values."""
    import dataclasses
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), '..', 'config', 'mpc.yaml')
    with open(path) as f:
        params = {name: value for section in yaml.safe_load(f).values() for name, value in section.items()}
    fields = [field.name for field in dataclasses.fields(MPCSettings)]
    assert set(fields) <= set(params), set(fields) - set(params)
    settings = MPCSettings(**{name: params[name] for name in fields})
    # YAML 1.1 reads 1.0e4 (no sign in the exponent) as a string
    numeric = [f.name for f in dataclasses.fields(MPCSettings) if isinstance(f.default, (int, float))]
    assert all(isinstance(params[name], (int, float)) for name in numeric), {n: params[n] for n in numeric}
    ones = np.ones(NUM_JOINTS)
    MPCProblem(settings, -ones, ones, ones, ones)
    assert len(params['q_home']) == NUM_JOINTS
    # The lookahead is at least the shield's braking time k1/k0 (or off)
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml')) as f:
        cbf = yaml.safe_load(f)['params']
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'cbf_shield.yaml')) as f:
        cbf.update(yaml.safe_load(f)['cbf_safety_filter']['ros__parameters'])   # behind the MPC
    T = params['human_lookahead_s']
    # at least the shield's (3/12/2026: 1.0 s, the MPC slows its approach to a person before the shield would)
    assert T == 0.0 or T >= cbf['k1_cbf'] / cbf['k0_cbf'] - 0.01, (T, cbf['k1_cbf'] / cbf['k0_cbf'])


def test_mpc_profiles_set_only_mpc_yaml_keys():
    """config/mpc_<profile>.yaml (easy_torque mpc_profile:=...) only overrides keys mpc.yaml declares, with their
    types, and leaves the FR3-only switches alone (speed and singularity rows stay off)."""
    import glob
    import os
    import yaml
    config = os.path.join(os.path.dirname(__file__), '..', 'config')
    with open(os.path.join(config, 'mpc.yaml')) as f:
        params = {name: value for section in yaml.safe_load(f).values() for name, value in section.items()}
    profiles = sorted(glob.glob(os.path.join(config, 'mpc_*.yaml')))
    assert profiles
    for path in profiles:
        with open(path) as f:
            doc = yaml.safe_load(f)
        (overrides,) = [node['ros__parameters'] for node in doc.values()]
        unknown = set(overrides) - set(params)
        assert not unknown, (path, unknown)
        for name, value in overrides.items():
            assert type(value) is type(params[name]) or (isinstance(value, float) and isinstance(params[name], int)), \
                (path, name, value, params[name])
        merged = {**params, **overrides}
        assert merged['speed_points'] == 0 and merged['sing_rows'] is False
        assert not merged['build_process'] or merged['fast_rate_hz'] > 0.0

# ── Branches ──

def _branched(M=3, k_b=2, **settings):
    return _problem(n_branches=M, branch_step=k_b, **settings)


def test_a_tree_has_common_inputs_then_one_sequence_per_branch():
    p = _branched(M=3, k_b=2)
    N, n = p.n_steps, p.n_joints
    assert p.nu == n * (2 + 3 * (N - 2)) and p.ns == p.n_pairs * N * 3
    assert np.array_equal(p.inputs[0, :2], p.inputs[2, :2])
    assert not set(p.inputs[0, 2:].ravel()) & set(p.inputs[1, 2:].ravel())
    assert sorted(set(p.inputs.ravel())) == list(range(p.nu))
    with pytest.raises(ValueError, match='branch_step'):
        _branched(k_b=0)


def test_each_branch_sees_the_rollout_of_its_own_sequence():
    p = _branched()
    rng = np.random.default_rng(1)
    p.begin_cycle(rng.normal(size=NUM_JOINTS), rng.normal(size=NUM_JOINTS), np.zeros(NUM_JOINTS))
    U = rng.normal(size=p.nu)
    rq, rqd, n = p.rows['q'], p.rows['qd'], p.n_joints
    for row, (k, i) in enumerate(p.nodes):
        q, qd = p.rollout(p.q0, p.qd0, p.branch_sequence(U, i))
        first = rq.start + n * row
        assert np.allclose(p.A[first:first + n, p.iU] @ U + p.q_free[k - 1], q[k - 1])
        first = rqd.start + n * row
        assert np.allclose(p.A[first:first + n, p.iU] @ U + p.qd_free[k - 1], qd[k - 1])


def test_equal_branches_give_the_single_plan():
    """Same rows on every branch: the tree has no reason to split, whatever the weights."""
    def run(p, weights=None):
        p.begin_cycle(0.1 * np.ones(NUM_JOINTS), 0.2 * np.ones(NUM_JOINTS), np.zeros(NUM_JOINTS), weights)
        for k in range(1, p.n_steps + 1):
            p.add_tracking_term(k, np.eye(NUM_JOINTS), 0.5 * np.ones(NUM_JOINTS), 10.0 * np.eye(NUM_JOINTS))
            for branch in range(p.n_branches):
                p.set_human_rows(k, np.eye(NUM_JOINTS)[0], [0.1], [0.05], p.q_free[k - 1], branch)
        return p.solve(np.zeros(p.nu))
    single = run(_problem(human_lookahead_s=0.3))
    tree = _branched(M=3, k_b=2, human_lookahead_s=0.3)
    U = run(tree, [0.5, 0.3, 0.2])
    assert U is not None
    for i in range(3):
        assert np.allclose(tree.branch_sequence(U, i), single, atol=1e-4)


def test_common_inputs_answer_for_every_mode_and_later_ones_for_their_own():
    """Mode 1 pushes joint 1 up from step 3 on, mode 2 lets it free. The later inputs differ; each
    branch keeps its own rows; the common inputs prepare for the mode that needs it."""
    p = _branched(M=2, k_b=2, qddot_max=5.0)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), [0.5, 0.5])
    a = np.eye(NUM_JOINTS)[0]
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, np.eye(NUM_JOINTS), np.zeros(NUM_JOINTS), 10.0 * np.eye(NUM_JOINTS))
        if k >= 3:
            p.set_human_rows(k, a, [0.18], [0.0], np.zeros(NUM_JOINTS), branch=0)   # 0.18 + q_1 ≥ d_safe + δ = 0.2
    U = p.solve(np.zeros(p.nu))
    assert U is not None and p.diag.max_slack < 1e-6
    q0, _ = p.rollout(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), p.branch_sequence(U, 0))
    q1, _ = p.rollout(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), p.branch_sequence(U, 1))
    assert np.all(q0[2:, 0] >= 0.02 - 1e-6)
    assert q1[-1, 0] < q0[-1, 0] - 1e-3        # the free branch stays closer to its target
    assert np.allclose(p.branch_sequence(U, 0)[:2 * NUM_JOINTS], p.branch_sequence(U, 1)[:2 * NUM_JOINTS])
    assert p.branch_sequence(U, 0)[0] > 0.0    # and the common input already moves for mode 1


def test_the_later_cost_of_a_branch_weighs_its_probability():
    def hessian_of_a_later_input(weights):
        p = _branched(M=2, k_b=1)
        p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), weights)
        col = p.inputs[1, 5, 0]
        return p.H[col, col], p.H[p.inputs[1, 0, 0], p.inputs[1, 0, 0]]
    later_rare, common_rare = hessian_of_a_later_input([0.9, 0.1])
    later_even, common_even = hessian_of_a_later_input([0.5, 0.5])
    assert later_even == pytest.approx(5.0 * later_rare)
    assert common_rare > 0.0 and common_even > 0.0


def test_lead_branch_overrides_the_largest_weight():
    p = _branched(M=2, k_b=2)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), [0.2, 0.8])
    p.lead_branch = 0
    assert p.most_probable_branch == 0
    U = np.arange(p.nu, dtype=float)
    seq = p.branch_sequence(U, 0).reshape(p.n_steps, NUM_JOINTS)
    assert np.array_equal(p.branch_sequence(p.shift_plan(U), 1)[:2 * NUM_JOINTS], seq[1:3].ravel())
    p.lead_branch = None
    assert p.most_probable_branch == 1


def test_shift_plan_takes_the_common_inputs_from_the_most_probable_branch():
    p = _branched(M=2, k_b=2)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), [0.2, 0.8])
    assert p.most_probable_branch == 1
    U = np.arange(p.nu, dtype=float)
    shifted = p.shift_plan(U)
    seq = p.branch_sequence(U, 1).reshape(p.n_steps, NUM_JOINTS)
    assert np.array_equal(p.branch_sequence(shifted, 1).reshape(p.n_steps, NUM_JOINTS)[:-1], seq[1:])
    assert np.array_equal(p.branch_sequence(shifted, 0)[:2 * NUM_JOINTS], seq[1:3].ravel())


def test_the_diagnostics_of_a_tree_stay_consistent():
    p = _branched(M=2, k_b=2)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS))
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, np.eye(NUM_JOINTS), np.ones(NUM_JOINTS), 10.0 * np.eye(NUM_JOINTS))
        p.set_human_rows(k, np.eye(NUM_JOINTS)[0], [0.05], [0.0], p.q_free[k - 1], branch=k % 2)
    U = p.solve(np.zeros(p.nu))
    assert U is not None and p.diag.solved
    assert p.diag.human_rows == p.n_steps
    assert p.diag.cost_full >= 0.0 and np.isfinite(p.diag.stage_cost) and np.isfinite(p.diag.lambda_human)


# ── Table rows ──────────────────────────────────────────────────────────────

def test_table_rows_add_a_block_and_one_slack_per_node():
    p = _problem(table_points=2)
    N, K = p.n_steps, p.n_pairs
    assert p.rows['table'].stop - p.rows['table'].start == 2 * N
    assert p.ns_human == K * N and p.ns == K * N + N
    assert 'table' not in _problem().rows and _problem().ns == K * N
    t = _branched(M=3, k_b=2, table_points=1)
    assert t.ns == t.n_pairs * t.n_steps * 3 + len(t.nodes) and len(t.nodes) == 2 + 3 * (t.n_steps - 2)


def test_table_row_is_the_linearised_height():
    """z̄ + jz·(q_k − q̄) + t ≥ table_height + table_margin + r, on the slack of its node; the rows
    start inert every cycle."""
    p = _problem(table_points=2, table_height=0.1, table_margin=0.05)
    rng = np.random.default_rng(7)
    p.begin_cycle(rng.normal(size=NUM_JOINTS), rng.normal(size=NUM_JOINTS), np.zeros(NUM_JOINTS))
    R = p.rows['table']
    assert not p.A[R, p.iU].any() and np.all(p.l[R] <= -INF)
    k = 4
    jz, z_bar, radii, q_bar = rng.normal(size=(2, NUM_JOINTS)), np.array([0.3, 0.2]), np.array([0.05, 0.06]), rng.normal(size=NUM_JOINTS)
    p.set_table_rows(k, jz, z_bar, radii, q_bar)
    slack = p.nu + p.ns_human + (k - 1)
    for j in range(2):
        row = R.start + 2 * (k - 1) + j
        ratios = []
        for _ in range(3):
            U, s = rng.normal(size=p.nu), rng.uniform(0.0, 0.1, size=p.ns)
            q, _ = p.rollout(p.q0, p.qd0, U)
            lhs = z_bar[j] + jz[j] @ (q[k - 1] - q_bar) + s[slack - p.nu]
            ratios.append((p.A[row] @ _z(p, U, s) - p.l[row]) / (lhs - (0.1 + 0.05 + radii[j])))
        assert ratios[0] > 0.0 and np.allclose(ratios, ratios[0])
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS))
    assert not p.A[R, p.iU].any() and np.all(p.l[R] <= -INF)


def test_a_table_row_holds_in_the_solution():
    """The task pulls joint 1 to -0.1; a 'point' with z = q_1 must stay at 0 + margin + r = 0.08."""
    p = _problem(table_points=1, table_height=0.0, table_margin=0.05)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS))
    goal = np.zeros(NUM_JOINTS)
    goal[0] = -0.1
    _track_joint_goal(p, goal)
    jz = np.eye(NUM_JOINTS)[0]
    for k in range(1, p.n_steps + 1):
        q_free = p.q_free[k - 1]
        p.set_table_rows(k, jz, [q_free[0] + 0.2], [0.03], q_free)    # z̄ = 0.2 at q̄_k = q_free
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    q, _ = p.rollout(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), U)
    assert np.all(0.2 + q[:, 0] >= 0.08 - 2e-3) and p.diag.max_slack < 1e-3


def test_table_rows_of_a_common_step_are_one_node():
    p = _branched(M=2, k_b=3, table_points=1)
    p.begin_cycle(np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS), np.zeros(NUM_JOINTS))
    p.set_table_rows(2, np.eye(NUM_JOINTS)[0], [0.3], [0.05], np.zeros(NUM_JOINTS), branch=1)    # k ≤ k_b: branch 0's node
    row = p.rows['table'].start + p.node_index[(2, 0)]
    assert np.isfinite(p.l[row]) and p.A[row, p.inputs[0, 0, 0]] != 0.0
    p.set_table_rows(5, np.eye(NUM_JOINTS)[0], [0.3], [0.05], np.zeros(NUM_JOINTS), branch=1)
    row = p.rows['table'].start + p.node_index[(5, 1)]
    assert p.A[row, p.inputs[1, 4, 0]] != 0.0 and p.A[row, p.inputs[0, 4, 0]] == 0.0


# ── Speed rows (13/11/2026): the Cartesian speed of the arm's points, in the plan ──

def test_a_speed_row_holds_in_the_solution():
    """A far goal pulls joint 1 fast; a point moved by joint 1 with a 0.8 m lever keeps under speed_max."""
    # slack_linear as config/mpc.yaml (1e4): the exact-penalty price the rows are shipped with
    p = _problem(qdot_max=3.0, qddot_max=20.0, speed_points=2, speed_max=0.3,
                 slack_linear=1e4)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    goal = np.zeros(7)
    goal[0] = 2.0
    _track_joint_goal(p, goal)
    c = np.zeros(7)
    c[0] = 0.8                       # v̂ᵀJ_p: 0.8 m/s per rad/s of joint 1
    for k in range(1, p.n_steps + 1):
        p.set_speed_rows(k, [c], 0)
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    _, qd = p.rollout(np.zeros(7), np.zeros(7), U)
    assert np.all(qd @ c <= 0.3 + 2e-3)
    assert qd[-1] @ c > 0.25         # it binds: without the row joint 1 would go far faster
    assert p.diag.max_slack < 1e-3


def test_speed_rows_start_inert_and_use_the_slack_when_the_arm_is_already_too_fast():
    p = _problem(qddot_max=1.0, speed_points=1, speed_max=0.3)
    c = np.zeros(7)
    c[0] = 0.8
    qd0 = np.zeros(7)
    qd0[0] = 1.0                     # 0.8 m/s now: q̈ 1 rad/s² cannot bring it to 0.3 within a step
    p.begin_cycle(np.zeros(7), qd0, np.zeros(7))
    R = p.rows['speed']
    assert np.all(p.A[R, p.iU] == 0.0) and np.all(np.isinf(p.l[R])) and np.all(np.isinf(p.u[R]))
    for k in range(1, p.n_steps + 1):
        p.set_speed_rows(k, [c], 0)
    U = p.solve(np.zeros(p.nu))
    assert U is not None             # soft: a slack, not an infeasible QP
    assert p.diag.max_slack > 0.1
    _, qd = p.rollout(np.zeros(7), qd0, U)
    assert np.all(np.diff(qd[:, 0]) < 0.0) and qd[0, 0] < qd0[0] - 0.04   # braking


# ── Fast re-solve (refresh): the QP at a new state with the linearisation kept ──────────────────────

def _fast_problem(**extra):
    settings = dict(human_lookahead_s=0.4, w_push=1000.0,
                    push_band=0.08, table_points=2, speed_points=2, workspace_rows=True, workspace_points=2,
                    sc_rows=2, slew_max=40.0, trust_region=1.0, terminal='soft')
    settings.update(extra)
    return _problem(**settings)


def _fast_data(p, seed=3):
    """One cycle's linearisation (every row kind), as the node would compute it at q̄_k."""
    rng = np.random.default_rng(seed)
    N, n = p.n_steps, p.n_joints
    return dict(C=rng.normal(size=(N, 6, n)), r0=rng.normal(size=(N, 6)), W=np.diag([1e3] * 3 + [10.0] * 3),
                q_bar=0.1 * rng.normal(size=(N, n)),
                a=rng.normal(size=(N, 2, n)), d=np.array([0.13, 0.30]), m=np.array([0.01, 0.0]),
                jz=rng.normal(size=(N, 2, n)), z=np.full((N, 2), 0.2), radii=np.array([0.05, 0.07]),
                c=rng.normal(size=(N, 2, n)), pos=rng.normal(size=(N, 2, 3)) * 0.3 + [0.0, 0.5, 0.4],
                jac=rng.normal(size=(N, 2, 3, n)), a_sc=rng.normal(size=(N, 2, n)), gap=np.array([0.03, 0.06]))


def _fast_build(p, data, q0, qd0, u_prev, targets, t=0.0):
    """The full build of a cycle: every term and row from the linearisation data, at this state and targets; t [s]:
    the build's nodes that much later, the moving obstacles' distances moved by data['rate']·t."""
    D = np.vstack((np.eye(3), np.zeros((3, 3))))
    p.begin_cycle(q0, qd0, u_prev)
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, data['C'][k - 1], data['r0'][k - 1] + D @ targets[k - 1], data['W'],
                            target=targets[k - 1], d_target=D)
        p.add_tracking_term(k, np.eye(p.n_joints), np.zeros(p.n_joints), 0.1 * np.eye(p.n_joints))
        q_bar = data['q_bar'][k - 1]
        rate = data.get('rate')
        d = data['d'] if rate is None else data['d'] + rate * t
        p.set_human_rows(k, data['a'][k - 1], d, data['m'], q_bar, push=data.get('push'), d_rate=rate)
        p.set_table_rows(k, data['jz'][k - 1], data['z'][k - 1], data['radii'], q_bar)
        p.set_speed_rows(k, data['c'][k - 1])
        p.set_workspace_rows(k, data['pos'][k - 1], data['jac'][k - 1], q_bar)
        p.set_sc_rows(k, data['a_sc'][k - 1], data['gap'], q_bar)


# The terms of 18/11/2026 too: the first pair a depth point (push=False) inside push_band_depth, with its own push
# and the damping of its approach speed (c moves with q̇_0), and the box / self-collision slacks priced apart
_DEPTH_TERMS = dict(push_band_depth=0.08, w_push_depth=500.0, w_depth_damping=300.0,
                    slack_scale_ws=10.0, slack_scale_sc=10.0)


@pytest.mark.parametrize('extra, push, rate, t_shift', [({}, None, None, 0.0), (_DEPTH_TERMS, [False, True], None, 0.0),
                                                       (_DEPTH_TERMS, [False, True], [-0.35, 0.0], 0.03),
                                                       ({}, [True, False], [-0.5, 0.2], 0.045)])
def test_refresh_is_the_full_build_at_the_new_state(extra, push, rate, t_shift):
    """g, l, u after refresh(x₁, targets₁) = those of the whole build at x₁, targets₁ (same linearisation); H, A untouched."""
    rng = np.random.default_rng(7)
    p0, p1 = _fast_problem(**extra), _fast_problem(**extra)
    data = dict(_fast_data(p0), push=push, rate=None if rate is None else np.array(rate))
    n, N = p0.n_joints, p0.n_steps
    x0 = (0.1 * rng.normal(size=n), 0.2 * rng.normal(size=n), rng.normal(size=n))
    x1 = (x0[0] + 0.01 * rng.normal(size=n), x0[1] + 0.05 * rng.normal(size=n), rng.normal(size=n))
    t0 = rng.normal(size=(N, 3)) * 0.3
    t1 = t0 + 0.01 * rng.normal(size=(N, 3))
    _fast_build(p0, data, *x0, t0)
    H, A = p0.H.copy(), p0.A.copy()
    p0.refresh(*x1, targets=t1, t_shift=t_shift)
    _fast_build(p1, data, *x1, t1, t_shift)
    keep = np.ones(p0.n_rows, dtype=bool)
    keep[p0.rows['u']] = False                       # the input box is set by solve()
    assert np.array_equal(p0.H, H) and np.array_equal(p0.A, A)
    assert np.allclose(p0.H, p1.H) and np.allclose(p0.A, p1.A)
    assert np.allclose(p0.g, p1.g, atol=1e-8)
    for mine, full in ((p0.l, p1.l), (p0.u, p1.u)):
        assert np.array_equal(np.isfinite(mine[keep]), np.isfinite(full[keep]))
        finite = keep & np.isfinite(full)
        assert np.allclose(mine[finite], full[finite], atol=1e-9)


def test_refresh_at_the_built_state_changes_nothing_and_solves_the_same():
    p = _fast_problem()
    data = _fast_data(p)
    rng = np.random.default_rng(1)
    x = (0.1 * rng.normal(size=p.n_joints), 0.1 * rng.normal(size=p.n_joints), np.zeros(p.n_joints))
    targets = rng.normal(size=(p.n_steps, 3)) * 0.3
    _fast_build(p, data, *x, targets)
    g, l, u = p.g.copy(), p.l.copy(), p.u.copy()
    U_full = p.solve(np.zeros(p.nu))
    p.refresh(*x, targets=targets)
    assert np.array_equal(p.g, g)
    rows = np.ones(p.n_rows, dtype=bool)
    rows[p.rows['u']] = False                        # the input box is set by solve()
    finite = rows & np.isfinite(l)
    assert np.array_equal(np.isfinite(p.l[rows]), np.isfinite(l[rows])) and np.allclose(p.l[finite], l[finite])
    U_fast = p.solve(np.zeros(p.nu))
    assert U_full is not None and np.allclose(U_fast, U_full, atol=1e-6)
    assert np.isnan(p.diag.cost_full) and p.diag.solved


def test_the_slew_rows_follow_the_tick():
    p = _fast_problem()
    data = _fast_data(p)
    z = np.zeros(p.n_joints)
    _fast_build(p, data, z, z, z, np.zeros((p.n_steps, 3)))
    up = p.rows['slew'].start
    assert p.u[up] == pytest.approx(40.0 * p.dt)
    u_prev = np.full(p.n_joints, 0.5)
    p.refresh(z, z, u_prev, tick=0.004)
    assert p.u[up] == pytest.approx(0.5 + 40.0 * 0.004) and p.l[up + p.n_joints] == pytest.approx(0.5 - 40.0 * 0.004)


def test_a_fractional_shift_interpolates_the_plan():
    p = _problem()
    U = np.arange(p.nu, dtype=float)
    assert np.allclose(p.shift_plan(U, 1.0), p.shift_plan(U))
    assert np.allclose(p.shift_plan(U, 0.0), U)
    assert np.allclose(p.shift_plan(U, 0.25), 0.75 * U + 0.25 * p.shift_plan(U))


# ── Recovery of violated distance rows, transfer to the fast ticks (2/12/2026) ───────────────────────────────────

def _row_bound(p, block, k, j):
    """The distance the row asks for at step k (pair j), in metres: (l + A_U·(G_k-free) ...) read back through the
    constraint at U = 0, s = 0 with the row's own scale removed."""
    row = p.rows[block].start + (k - 1) * p.n_pairs + j
    scale = p.A[row, p.nu + (k - 1) * p.n_pairs + j]
    return p.l[row] / scale


@pytest.mark.parametrize('k', [1, 3, 10])
def test_a_violated_row_asks_only_for_what_the_arm_can_win_back(k):
    """human_recover_accel: d_k ≥ target + min(0, h_0 + ½·a·(k·dt)²) instead of d_k ≥ target. With q̄ = q_0 the bound
    (at U = 0) moves down by exactly the violation that cannot be recovered by step k; a row not violated, and the
    same row with the recovery off, keep the plain bound."""
    a_rec = 2.0
    rng = np.random.default_rng(11)
    base, rec = _problem(human_lookahead_s=0.0), _problem(human_lookahead_s=0.0, human_recover_accel=a_rec)
    a = rng.normal(size=(2, 7))
    target = base.cfg.d_safe + base.cfg.delta
    d_bar = np.array([target - 0.05, target + 0.05])          # pair 0 violated by 5 cm, pair 1 clear
    for p in (base, rec):
        _state(p, q0=np.zeros(7))
        p._reset_human_rows()
        p.set_human_rows(k, a, d_bar, np.zeros(2), np.zeros(7))   # q̄_k = q_0: h_0 = d̄ − target
    back = 0.5 * a_rec * (k * base.dt) ** 2
    expected = min(-0.05 + back, 0.0)
    assert _row_bound(rec, 'human', k, 0) - _row_bound(base, 'human', k, 0) == pytest.approx(expected, abs=1e-12)
    assert _row_bound(rec, 'human', k, 1) == pytest.approx(_row_bound(base, 'human', k, 1), abs=1e-12)


def test_depth_rows_and_arm_rows_have_their_own_recovery():
    """push=False marks a depth point: depth_recover_accel there, human_recover_accel on the others."""
    p = _problem(human_lookahead_s=0.0, human_recover_accel=0.0, depth_recover_accel=1.0)
    base = _problem(human_lookahead_s=0.0)
    a = np.random.default_rng(12).normal(size=(2, 7))
    d_bar = np.full(2, p.cfg.d_safe + p.cfg.delta - 0.05)
    for q in (p, base):
        _state(q)
        q._reset_human_rows()
        q.set_human_rows(2, a, d_bar, np.zeros(2), np.zeros(7), push=np.array([True, False]))
    assert _row_bound(p, 'human', 2, 0) == pytest.approx(_row_bound(base, 'human', 2, 0), abs=1e-12)   # arm: plain
    assert _row_bound(p, 'human', 2, 1) < _row_bound(base, 'human', 2, 1) - 0.04                       # depth: relaxed


def test_the_transfer_to_the_fast_ticks_gives_the_same_problem():
    """transfer_state / from_transfer (the build process): static members left out, A as values on its pattern; the
    rebuilt problem holds the same matrices and solves to the same plan, and its pickle is far smaller."""
    import pickle
    rng = np.random.default_rng(13)
    p = _problem(human_lookahead_s=0.2, slew_max=20.0)
    p.begin_cycle(rng.normal(size=7) * 0.3, rng.normal(size=7) * 0.2, rng.normal(size=7))
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, np.eye(7), rng.normal(size=7) * 0.1, 10.0 * np.eye(7))
        p.set_human_rows(k, rng.normal(size=(2, 7)), np.array([0.1, 0.3]), np.zeros(2), rng.normal(size=7) * 0.1)
    template = _problem(human_lookahead_s=0.2, slew_max=20.0)
    state = p.transfer_state()
    q = template.from_transfer(pickle.loads(pickle.dumps(state)))
    for name in ('H', 'g', 'A', 'l', 'u', 'dl', 'du', 'dg'):
        assert np.array_equal(getattr(p, name), getattr(q, name)), name
    assert len(pickle.dumps(state)) < 0.6 * len(pickle.dumps(p))
    U_bar = np.zeros(p.nu)
    assert np.array_equal(p.solve(U_bar), q.solve(U_bar))


def test_the_cached_regularisation_gives_the_same_hessian():
    """_add_regularisation builds its Hessian once per tick and copies it in: the second cycle's H equals a fresh
    problem's at the same state."""
    rng = np.random.default_rng(14)
    x = rng.normal(size=7) * 0.3, rng.normal(size=7) * 0.2, rng.normal(size=7)
    warm, fresh = _problem(slew_max=20.0), _problem(slew_max=20.0)
    warm.begin_cycle(*(rng.normal(size=7) for _ in range(3)), tick=0.004)
    warm.begin_cycle(*x, tick=0.004)
    fresh.begin_cycle(*x, tick=0.004)
    assert np.array_equal(warm.H, fresh.H) and np.array_equal(warm.g, fresh.g)


@pytest.mark.parametrize('branches', [1, 3])
def test_row_screening_gives_the_full_qps_solution(branches):
    """screen_rows (6/12/2026): DAQP on the rows near binding, checked on the rest, is the full QP's optimum, at a
    build and at the fast re-solves after it, with limit rows and human rows binding on every branch."""
    rng = np.random.default_rng(3)
    on, off = (_problem(n_branches=branches, q_lim=1.0, qddot_max=4.0, trust_region=0.0,
                        screen_rows=flag) for flag in (True, False))
    q, qd, u_prev, U = np.zeros(7), np.zeros(7), np.zeros(7), np.zeros(on.nu)
    screened_rows = []
    for cycle in range(40):
        if cycle % 8 == 0:
            goal = rng.uniform(-2.0, 2.0, 7)
            a = rng.normal(size=(1, 7))
            a /= np.linalg.norm(a)
            reach = rng.uniform(-0.2, 0.2)            # the row wants a·q_k ≥ reach: binding about half the time
        plans = []
        for p in (on, off):
            p.begin_cycle(q, qd, u_prev)
            _track_joint_goal(p, goal)
            for b in range(branches):
                for k in range(1, p.n_steps + 1):
                    p.set_human_rows(k, a, np.array([p.cfg.d_safe + p.cfg.delta - reach + 0.05 * b]), np.zeros(1),
                                     np.zeros(7), branch=b)
            plans.append(p.solve(p.shift_plan(U)))
            # two fast re-solves on the build's QP, from a state a little further on
            for tick in (1, 2):
                p.refresh(q + 0.002 * tick * qd, qd, u_prev)
                plans.append(p.solve(p.shift_plan(U)))
                p.fast = False
        n = len(plans) // 2
        for x, y in zip(plans[:n], plans[n:]):
            assert x is not None and y is not None
            assert np.allclose(x, y, atol=1e-7)
        screened_rows.append(int(on._daqp_sense[0].sum()) if on._daqp_sense is not None else 0)
        U = plans[n]
        u_prev = on.first_input(U)
        z = on.A_dyn @ np.concatenate([q, qd]) + on.B_dyn @ u_prev
        q, qd = z[:7], z[7:]
    assert max(screened_rows) < on.A.shape[0] - on.nz      # the fast workspace never needed every row
