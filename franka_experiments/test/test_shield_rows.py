"""Shield-aware MPC (2/12/2026): the CBF's rows on the MPC's u_0 (utils/shield_rows.py, MPCProblem.set_shield_rows).

- off (shield_rows 0): no block, no column, the same QP and solution as before;
- the message round trip, and h(q̇) = h_base + γ·aᵀq̇ reproduces the CBF's own build_row_rhs;
- on: u_0 keeps every row (aᵀu_0 ≥ −h), the rows of a family share one slack, used only when nothing else works;
- the fast re-solves move the bound with q̇_0 (refresh) and take a new row set between builds.
Pure numpy + DAQP, no ROS.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from franka_experiments.utils import shield_rows as sr
from franka_experiments.utils.cbf_qp_assembly import build_row_rhs
from franka_experiments.utils.mpc_problem import MPCProblem, MPCSettings



def _problem(**settings) -> MPCProblem:
    n = 7
    return MPCProblem(MPCSettings(**settings), q_min=-2.5 * np.ones(n), q_max=2.5 * np.ones(n),
                      qdot_max=2.0 * np.ones(n), qddot_max=5.0 * np.ones(n))


def _goal(p, goal, weight=1000.0):
    for k in range(1, p.n_steps + 1):
        p.add_tracking_term(k, np.eye(7), goal, weight * np.eye(7))


def test_off_is_the_same_qp_and_solution():
    """shield_rows 0 is what the MPC was before: same layout, same matrices, same solution."""
    p0 = _problem(slew_max=20.0)
    assert p0.n_shield == 0 and p0.n_shield_slack == 0 and 'shield' not in p0.rows
    assert p0.ns == p0.is_slew - p0.nu + p0.n_slew
    p0.begin_cycle(np.zeros(7), np.full(7, 0.1), np.zeros(7))
    _goal(p0, np.full(7, 0.2))
    U0 = p0.solve(np.zeros(p0.nu))
    p1 = _problem(slew_max=20.0, shield_rows=4)
    p1.begin_cycle(np.zeros(7), np.full(7, 0.1), np.zeros(7))
    _goal(p1, np.full(7, 0.2))
    U1 = p1.solve(np.zeros(p1.nu))                      # rows inert: the same plan
    assert p1.n_rows == p0.n_rows + 4 + sr.N_GROUPS and p1.nz == p0.nz + sr.N_GROUPS   # rows + slack bounds
    assert np.allclose(U0, U1, atol=1e-6)


def test_message_round_trip():
    rng = np.random.default_rng(0)
    A = rng.normal(size=(3, 7))
    data = sr.encode(7, 12.5, A, [0.1, -0.2, 0.3], [10.5, 10.5, 2.0], [0, 1, 5], [0, -1, 1], np.arange(8.0), 150.0)
    rows = sr.decode(data)
    assert rows.n == 3 and rows.snap_id == 7 and rows.stamp == 12.5 and rows.slew_rate == 150.0
    assert np.allclose(rows.A, A) and list(rows.group) == [0, 1, 5] and list(rows.source) == [0, -1, 1]
    assert np.allclose(rows.rho, np.arange(8.0))
    assert sr.decode(data[:-1]) is None and sr.decode([1.0] + data[1:]) is None
    empty = sr.decode(sr.encode(1, 0.0, np.zeros((0, 7)), [], [], [], [], np.ones(8)))
    assert empty.n == 0 and empty.lower(np.zeros(7)).size == 0


def test_affine_form_reproduces_the_cbf_rhs():
    """h_base + γ·aᵀq̇ is build_row_rhs at ANY q̇ (barrier rows on q̇_cbf, rate caps on q̇)."""
    rng = np.random.default_rng(1)
    n_c, n_cap, n_rtr = 5, 2, 1
    con = SimpleNamespace(A=rng.normal(size=(n_c, 7)), h_bar=rng.normal(size=n_c), v_obs=rng.uniform(0, 0.3, n_c),
                          jdot_qdot=rng.normal(size=n_c), b_ff=None, n_cap=n_cap, n_rtr=n_rtr,
                          cap_v=rng.uniform(0.1, 0.5, n_cap), group=np.array([0, 1, 3, 4, 5]),
                          links=('1:link_4#2', 'sc:a/b', 'sing:tool0', 'cap:tool0#1', 'spd:link_6#0'),
                          k0_row=None, k1_row=None)
    kw = dict(k0=25.0, k1=10.5, retreat_horizon=0.2, speed_horizon=0.3)
    qd = rng.normal(size=7)
    h, _ = build_row_rhs(con, qd, qd, **kw)
    A, h_base, gain, group, source = sr.rows_from_snapshot(con, h, qd, qd, k1=10.5, retreat_horizon=0.2,
                                                         speed_horizon=0.3)
    for _ in range(3):
        qd2 = rng.normal(size=7)
        h2, _ = build_row_rhs(con, qd2, qd2, **kw)
        assert np.allclose(h_base + gain * (A @ qd2), h2)
    assert list(source) == [1, -1, -1, 0, 0]
    # prediction rows (a price, not a barrier) can be left out
    con.group = np.array([0, 6, 3, 4, 5])
    assert sr.rows_from_snapshot(con, h, qd, qd, k1=10.5, retreat_horizon=0.2, speed_horizon=0.3,
                                 exclude_groups=(6,))[0].shape[0] == 4


def test_u0_keeps_the_rows():
    """A goal pulling every joint up, a row that wants a·u_0 ≥ 1 the other way: u_0 obeys the row."""
    p = _problem(shield_rows=4)
    qd0 = np.zeros(7)
    p.begin_cycle(np.zeros(7), qd0, np.zeros(7))
    _goal(p, np.full(7, 0.3))
    a = np.array([-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])          # u_0[0] ≤ −1 ...
    rows = sr.ShieldRows(0, 0.0, a[None], np.array([1.0]), np.array([10.5]), np.array([0]), np.array([0]),
                         np.ones(8))
    assert p.set_shield_rows(rows.A, rows.h_base, rows.gain, rows.group) == 1
    U = p.solve(np.zeros(p.nu))
    u0 = U[:7]
    assert a @ u0 >= rows.lower(qd0)[0] - 1e-3              # a·u_0 ≥ −1 ⇔ u_0[0] ≤ 1
    p2 = _problem(shield_rows=4)
    p2.begin_cycle(np.zeros(7), qd0, np.zeros(7))
    _goal(p2, np.full(7, 0.3))
    free = p2.solve(np.zeros(p2.nu))[:7]
    assert free[0] > 1.5                                    # without the row the goal pulls u_0[0] well past it


def test_conflicting_rows_use_the_family_slack():
    """Two rows of one family that no u_0 satisfies (u_0[0] ≥ 2 and ≤ −2): solved, on the slack."""
    p = _problem(shield_rows=4)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _goal(p, np.zeros(7))
    A = np.array([[1.0, 0, 0, 0, 0, 0, 0], [-1.0, 0, 0, 0, 0, 0, 0]])
    assert p.set_shield_rows(A, np.array([-2.0, -2.0]), np.zeros(2), np.array([1, 1])) == 2
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    assert abs(U[0]) < 0.1                                  # the midpoint: one slack, two rows


def test_rows_beyond_the_block_and_degenerate_rows_are_dropped():
    p = _problem(shield_rows=2)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    A = np.vstack((np.zeros(7), np.eye(7)[:3]))
    assert p.set_shield_rows(A, np.ones(4), np.ones(4), np.zeros(4, int)) == 2
    R = p.rows['shield']
    assert np.all(np.isfinite(p.l[R]))


def test_fast_resolve_moves_the_bound_with_qd0_and_takes_new_rows():
    """refresh() evaluates −h_base − γ·aᵀq̇_0 at the new q̇_0; a new row set between builds replaces the old."""
    p = _problem(shield_rows=2)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _goal(p, np.full(7, 0.3))
    a = np.array([-1.0, 0, 0, 0, 0, 0, 0])
    p.set_shield_rows(a[None], np.array([1.0]), np.array([10.0]), np.array([0]))
    p.solve(np.zeros(p.nu))
    qd0 = np.array([0.1, 0, 0, 0, 0, 0, 0])                    # moving up: −h − γ·a·q̇ = −1 + 1 = 0 → u_0[0] ≤ 0
    p.refresh(np.zeros(7), qd0, np.zeros(7))
    row = p.rows['shield'].start
    assert p.l[row] == pytest.approx(0.0, abs=1e-9)
    U = p.solve(np.zeros(p.nu))
    assert U[0] <= 1e-3
    # a new set between two builds: u_0[1] ≤ 0.5, and the old row gone
    b = np.array([0, -1.0, 0, 0, 0, 0, 0])
    p.set_shield_rows(b[None], np.array([0.5]), np.array([0.0]), np.array([2]))
    p.refresh(np.zeros(7), qd0, np.zeros(7))
    U = p.solve(np.zeros(p.nu))
    assert U[1] <= 0.5 + 1e-3 and U[0] > 0.5


def test_u0_box_is_the_shields_slew_box():
    """u0_box keeps u_0 within the shield's slew box even against a row and a goal that want more."""
    p = _problem(shield_rows=2)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _goal(p, np.full(7, 0.3))
    p.set_shield_rows(np.array([[-1.0, 0, 0, 0, 0, 0, 0]]), np.array([-3.0]), np.zeros(1), np.array([0]))  # u_0[0] <= -3
    p.u0_box = (np.full(7, -0.5), np.full(7, 0.5))
    U = p.solve(np.zeros(p.nu))
    assert np.all(np.abs(U[:7]) <= 0.5 + 1e-3)
    assert U[0] == pytest.approx(-0.5, abs=1e-3)       # as far toward the row as the box lets it
    p.u0_box = (np.full(7, 6.0), np.full(7, 7.0))      # beyond the accel box (5): the box edge nearest
    U = p.solve(np.zeros(p.nu))
    assert np.allclose(U[:7], 5.0, atol=1e-3)


def test_u0_box_that_leaves_out_the_limit_braking_is_widened_to_it():
    """9/12/2026: the CBF's slew box on u_0 accelerating a joint that must brake hard for its limit (the limit rows
    relaxed to the hardest braking) made the QP primal infeasible: solved again with that braking in the box."""
    p = _problem(shield_rows=2)
    q0, qd0 = np.zeros(7), np.zeros(7)
    q0[0], qd0[0] = 2.2, 1.6                         # stopping distance 0.256 rad: past q_max − margin even braking
    p.begin_cycle(q0, qd0, np.zeros(7))
    _goal(p, q0)
    p.u0_box = (np.zeros(7), np.full(7, 0.5))      # the CBF speeding joint 1 up toward its limit
    U = p.solve(np.zeros(p.nu))
    assert U is not None and p.diag.status == 'solved'
    assert U[0] == pytest.approx(p.u_brake[0, 0], abs=1e-3)   # the hardest braking, below the slew box
    assert np.all(U[1:7] >= -1e-6) and np.all(U[1:7] <= 0.5 + 1e-6)   # the other joints still in it


def test_a_fast_tick_pushed_toward_a_limit_since_the_build_stays_solvable():
    """9/12/2026: refresh sets the limit rows at the tick's state with its own braking (it kept the build's): a joint
    the CBF pushed fast toward its limit after the build is braked, not left with an infeasible QP."""
    p = _problem(shield_rows=2)
    p.begin_cycle(np.zeros(7), np.zeros(7), np.zeros(7))
    _goal(p, np.zeros(7))
    assert p.solve(np.zeros(p.nu)) is not None
    q0, qd0 = np.zeros(7), np.zeros(7)
    q0[0], qd0[0] = 2.2, 1.6                         # past what even the hardest braking keeps inside
    p.refresh(q0, qd0, np.zeros(7))
    p.u0_box = (np.zeros(7), np.full(7, 0.5))
    U = p.solve(np.zeros(p.nu))
    assert U is not None
    assert U[0] == pytest.approx(p.u_brake[0, 0], abs=1e-3) and p.u_brake[0, 0] < -4.9
