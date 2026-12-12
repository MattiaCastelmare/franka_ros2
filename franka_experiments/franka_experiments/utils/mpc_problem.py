"""Condensed QP of the MPC: double integrator in joint space, input q̈.

Pure NumPy + DAQP, no ROS and no Pinocchio: the node computes the kinematics,
the human forecast and the distances, and passes numbers in. Notation and
formulas follow "MPC per la tesi — guida di studio", sections 7.2–7.6.

Horizon
    x_k = (q_k, q̇_k), u_k = q̈_k (k = 0..N-1). x_0 is measured, x_1..x_N are predicted.
        q_k = q_free,k  + G_k U,      q_free,k  = q_0 + k·dt·q̇_0
        q̇_k = qd_free,k + V_k U,      qd_free,k = q̇_0
    U = (u_0, ..., u_{N-1}) ∈ R^{7N}. G_k, V_k (7 × 7N) are the block rows k of
    Γ_q ⊗ I_7 and Γ_v ⊗ I_7.

Decision vector
    z = (U, s), with s ∈ R^{K·N} one slack per human row (K pairs per step, padded), then
    (table_points > 0) one slack per node for its table rows, then (speed_points > 0) one per node for
    its speed rows, then (workspace_rows) one per node for its workspace rows, then (sc_rows > 0) one per
    node for its self-collision rows, then (sing_rows) one per node for its two singularity rows, then
    (slew_max > 0) one per joint for the slew rows.

QP form
    min ½ zᵀ H z + gᵀ z   s.t.   l ≤ A z ≤ u

Row blocks of A, in this order and with a FIXED size, so that every cycle only
updates values (the build process hands the fast ticks only the values, the last build's
multipliers stay a meaningful first active set):
    'u'      I on U          |u_k| ≤ q̈_max, intersected with the trust region around Ū
    's'      I on s          s ≥ 0
    'q'      G_1..G_N        q_min + margin ≤ q_k ≤ q_max − margin
    'qd'     V_1..V_N        |q̇_k| ≤ qdot_scale · q̇_max
    'stop'   G_k + c·V_k     q_min + margin ≤ q_k + c·q̇_k ≤ q_max − margin,  c = max(v̄/q̈_max, dt/2)
                             (at every step the arm can still stop inside the limits, in continuous time)
    'term'   V_N             q̇_N = 0                               (terminal == 'hard')
    'human'      a_jᵀ G_k | +1             d̄_j + a_jᵀ(q_k − q̄_k) ≥ d_safe + δ + m_j − s_jk
    'lookahead'  a_jᵀ(G_k + T V_k) | +1    the same + T·a_jᵀq̇_k       (human_lookahead_s T > 0)
    'table'      J_z,c G_k | +1             z̄_c + J_z,c(q_k − q̄_k) ≥ table_height + table_margin + r_c − t_k
                                            (table_points > 0: the lowest control points of each step)
    'speed'      c_p V_k | −1               c_p·q̇_k ≤ speed_max + w_k,  c_p = v̂ᵀJ_p(q̄_k)
                                            (speed_points > 0: the speed of the arm's points, utils/arm_speed.py)
    'ws'         c G_k | +1                 c·q_k + o_k ≥ b: the CBF's workspace box on the tool points
                                            (workspace_rows: floor z ≥ z_min, ceiling z ≤ z_max, reach ≤ r_max)
    'sc'         a G_k | +1                 ḡ + a(q_k − q̄_k) + c_k ≥ sc_margin: the CBF's self-collision pairs
                                            (sc_rows > 0), a = n̂ᵀ(J_a − J_b) at q̄_k, on a slack per node
    'sing'       g G_k | +1                 m̄ + g(q_k − q̄_k) + c_k ≥ floor: the task's side of the shoulder and
                                            wrist singularities (sing_rows), m = the wrist centre in front of the
                                            joint_1 axis / joint_5, g = ∇m at q̄_k (the caller's)
    'slew'       I on u_0 | ∓1              |u_0 − u_prev| ≤ slew_max·dt + e, per joint (slew_max > 0): the step of
                                            the command between ticks, soft on its own slack e (price slack_slew)
The two human blocks share the slacks: together they hold d + T·min(ḣ, 0) ≥ d_safe + δ + m.
The speed rows bound ‖J_p q̇_k‖ along the direction v̂ the previous plan moved point p at step k (the
norm linearised where it binds, as the CBF's link-speed rows): the KUKA stops external control when a
point of the arm passes ~0.5 m/s, and qddot_to_velocity's guard used to cut the planned command for it.
The table is a known plane, so the plan already keeps off it instead of dodging the person downward;
the CBF downstream still guards it from the depth (the table as measured, and anything else).

Branches (contingency MPC, n_branches M > 1)
    What the person will do is not known yet, so the inputs before step k_b = branch_step are common
    to all branches, and after it each branch has its own:
        U = (u_0..u_{k_b-1},  u¹_{k_b}..u¹_{N-1},  ...,  uᴹ_{k_b}..uᴹ_{N-1}) ∈ R^{7(k_b + M(N-k_b))}
    Branch i has q^i_k = q_free,k + G_k U^i, with U^i its input sequence. Steps up to k_b are one node of
    the tree, later steps one node per branch; the cost terms of a branch's own nodes weigh its
    probability π_i. Branch i has its own human rows at EVERY step: the common inputs answer for all
    the modes, the later ones only for their own. M = 1 is the single plan above.

One cycle (the node calls them in this order):
    begin_cycle(q0, qd0, u_prev, weights)
    add_tracking_term(k, C, r, W)          any number, k = 1..N
    set_human_rows(k, a, d_bar, margin, q_bar_k, branch)   k = 1..N
    set_table_rows(k, jz, z_bar, radii, q_bar_k, branch)    k = 1..N (table_points > 0)
    U = solve(U_bar)                       None if the QP was not solved
    diag                                   MPCDiagnostics of that solve

Solver: DAQP (dense active set): with several distance rows active it solves in ~1.5 ms what OSQP (ADMM, removed)
needed 100+ ms for.
"""

import copy
from dataclasses import dataclass
from typing import Optional, Tuple

import daqp
import numpy as np
from scipy import sparse

from franka_experiments.utils.constants import NUM_JOINTS


DAQP_INF = 1e30       # DAQP's infinite bound
DAQP_EQUALITY = 5     # DAQP sense of a row with l = u
SCREEN_ROUNDS = 6     # row screening: at most this many solves (each round adds the rows the last one violated)
SCREEN_TOL = 1e-8     # a row left out counts as violated beyond this (relative to its bound)
DAQP_STATUS = {1: 'solved', 2: 'solved soft', -1: 'primal infeasible', -2: 'cycling',
               -3: 'unbounded', -4: 'iteration limit', -5: 'nonconvex', -6: 'overdetermined',
               -7: 'time limit'}
SHIELD_FAMILIES = 8   # slack columns of the shield rows: one per CBF row family (cbf_state_rows.N_SLACK)
BINDING_TOL = 1e-3    # [m] a human row within this of its bound counts as binding


def _as_slice(cols):
    """cols (int array) as a slice when contiguous and increasing (a basic-index view), else cols itself."""
    cols = np.asarray(cols)
    if cols.size and cols[-1] - cols[0] + 1 == cols.size and (cols.size == 1 or np.all(np.diff(cols) == 1)):
        return slice(int(cols[0]), int(cols[-1]) + 1)
    return cols


@dataclass
class MPCSettings:
    """Starting values from the guide (section 8); the weights are to tune on the replays."""
    dt: float = 0.05              # [s]
    n_steps: int = 10             # N: horizon N·dt = 0.5 s
    pairs_per_step: int = 4       # K human rows per step, fixed (unused rows are padded)
    n_branches: int = 1           # M: plans that differ after branch_step, one per human mode (daqp only)
    branch_step: int = 3          # k_b: u_0..u_{k_b-1} are common to the branches

    # Safety: same d_safe as the CBF, delta on top so the shield rarely has to act
    d_safe: float = 0.15          # [m]
    delta: float = 0.05           # [m]
    # T [s]: next to d_k ≥ d_safe + δ + m, a second row d_k + T·ḣ_k ≥ the same (ḣ_k = a·q̇_k, the
    # robot's own approach speed): the robot slows down T·|ḣ| before the distance, as the shield's
    # HOCBF does with T = k1_cbf/k0_cbf. Only tighter, never looser. 0 = the position rows only
    human_lookahead_s: float = 0.0
    # Early push: a soft cost w_push·(d_safe + δ + m + push_band − d_k)² on every human pair inside the band above the
    # hard row, so the plan moves away gradually instead of a late 6-8 rad/s² burst when the row binds. 0 = off
    push_band: float = 0.0        # [m]
    w_push: float = 0.0           # [cost/m²], same units as w_position
    # Speed-dependent band (ISO/TS 15066's v_h·T term): a pair closing at −d_rate > 0 pushes from
    # push_band + push_speed_s·(−d_rate), at most push_speed_band_max more: the robot gives way earlier only to what
    # comes at it fast. 0 = off
    push_speed_s: float = 0.0          # [s]
    push_speed_band_max: float = 0.25  # [m]
    # Depth points on a band of their own: on push_band (their distance carries the blind halo) a still object held
    # the tool off the task for good, with no band the row switched on and off while the arm skirted it. Inside
    # push_band_depth they get a distance push (w_push_depth, 0 = none) and a DAMPING of their approach speed,
    # w_depth_damping·ρ·ḣ_k² with ḣ_k = a·q̇_k and ρ = (b − d̄)/push_band_depth ramping in from the band's edge (zero at
    # rest: it moves no equilibrium, it brakes the in-and-out motion). 0 band = nothing on depth points
    push_band_depth: float = 0.0  # [m]
    w_push_depth: float = 0.0     # [cost/m²]
    w_depth_damping: float = 0.0  # [cost·s²/m²]
    # The table, a horizontal plane in the base frame: the table_points control points lowest at q̄_k
    # keep table_margin above it (plus their radius), on a slack per step. 0 points = no table rows
    table_points: int = 0
    table_height: float = 0.0     # [m] z of the table top in the base frame
    table_margin: float = 0.05    # [m]
    # Cartesian speed of the arm's points (utils/arm_speed.py): speed_points rows per node,
    # ‖J_p q̇_k‖ ≤ speed_max along the direction of the previous plan, on a slack per node.
    # 0 points = no speed rows
    speed_points: int = 0
    speed_max: float = 0.43       # [m/s]
    speed_activate_frac: float = 0.5   # a row only where the previous plan moves the point faster than this·speed_max
    # The CBF's workspace box on the tool points (tool0 and the gripper tip, 16/11/2026): floor z ≥ z_min,
    # ceiling z ≤ z_max, reach √(x² + y²) ≤ reach_max, linearised at q̄_k, on a slack per node. Without it
    # the MPC alone dived to the table to get away from a person (real run C2: tip at z 0.059 m; the
    # table rows only keep the lowest points ~6 cm up). False = no workspace rows
    workspace_rows: bool = False
    workspace_points: int = 2          # tool points per node (the caller passes this many)
    workspace_z_min: float = 0.20      # [m]
    workspace_z_max: float = 0.75      # [m]
    workspace_reach_max: float = 0.72  # [m]
    # The CBF's self-collision pairs (16/11/2026): up to sc_rows capsule pairs per node, the closest at q̄_k within
    # the caller's horizon, held at gap ≥ sc_margin on a slack per node. The MPC alone had none: only the joint
    # limits kept the arm off itself. 0 = no self-collision rows
    sc_rows: int = 0
    sc_margin: float = 0.02            # [m] as the CBF's self_collision_row_margin
    # The task's side of the singularities: two rows per node, m_j(q_k) ≥ floor_j linearised at q̄_k, for the shoulder
    # (m = the wrist centre's distance in front of the joint_1 axis) and the wrist (m = joint_5); the caller sets them
    # (mpc_commander.sing_rows, only while the arm is on the task's side). Signed and smooth across the singularity,
    # unlike σ_min. Without them dodges took the wrist centre behind the joint_1 axis, far off the task. False = none
    sing_rows: bool = False
    # rho must stay above the multipliers of the human rows (~450 with w_position 1000:
    # they grow with the task weights) for the penalty to be exact.
    slack_linear: float = 1e3     # rho: exact L1 penalty
    # Price of the workspace box (floor z_min, ceiling, reach) and of the self-collision rows, times the slack price
    # above (18/11/2026). With one price for every row, a person close to the arm was traded 1:1 against the floor
    # and the arm's own links: the tip went to 0.184-0.188 m (box 0.20) and two links to 4.8 cm in real runs.
    slack_scale_ws: float = 1.0
    slack_scale_sc: float = 1.0
    slack_scale_sing: float = 1.0
    slack_quadratic: float = 1e3  # sigma: keeps the slack block strictly convex

    # Recovery of an already violated distance row: its bound at step k is relaxed to
    #   d_k ≥ d_safe + δ + m + min(0, h_0 + ½·a_rec·(k·dt)²),   h_0 = d̄ + a·(q_0 − q̄_k) − (d_safe + δ + m)
    # (what the arm can win back by then). Asking the whole gap at k = 1 needs q̈ no arm has: the slack took it and the
    # plan sat on the q̈ bounds, chasing every flicker of the distance. Rows not violated: unchanged. 0 = off
    human_recover_accel: float = 0.0   # [m/s²] rows of the tracked arms and the known spheres
    depth_recover_accel: float = 0.0   # [m/s²] depth rows (they carry real_time_distance's blind band, ~10 cm)
    # Slew rate of the command (16/11/2026): |u_0 − u_prev| ≤ slew_max·dt per joint, on its own slack priced
    # slack_slew (L1, rad/s²) + slack_slew_quadratic: above the jerk cost, so the step stays under the limit
    # in normal running, below the safety rows' slack, so a dodge or a joint-limit brake can still exceed it
    # and the QP is always solvable (a hard limit left 0.2-0.8 % of the QPs unsolved in replay). 0 = off
    slew_max: float = 0.0            # [rad/s³]
    slack_slew: float = 50.0         # [cost per rad/s²]: between the jerk cost (~25 at a 3 rad/s² step) and
                                     # the safety rows (~100 per rad/s² of u_0 at slack_linear 1e4)
    slack_slew_quadratic: float = 10.0

    # Limits
    qdot_scale: float = 0.7       # |q̇_k| ≤ qdot_scale · q̇_max (headroom for the shield)
    joint_margin: float = 0.05    # [rad]
    terminal: str = 'soft'        # 'soft' (w_terminal on q̇_N) | 'hard' (q̇_N = 0) | 'none'
    # [rad/s²] |U − Ū|∞ around the shifted plan, 0 = off (widened to keep the hardest braking
    # the limit rows count on). Off by default: on the demo it made a QP infeasible.
    trust_region: float = 0.0
    # The fast re-solves (refresh) of one build keep a DAQP workspace: set up once on the build's H and A, then only
    # the cost vector and the bounds change, and the next solve starts from the last active set (20/11/2026)
    fast_hot_start: bool = True
    # DAQP only on the rows near binding, checked on all the others (_solve_daqp, 6/12/2026): exact, ~30x faster on a
    # branched plan. screen_margin [rad/s²]: a row within this distance in U of binding at the shifted plan is in
    screen_rows: bool = True
    screen_margin: float = 0.5
    # DAQP time budget [ms] per QP (9/12/2026, 0 = none): with with the person on the robot every human row of a 3-branch
    # plan binds with slack and DAQP took ~1000 iterations, 40-110 ms a build (the 100 ms watchdog braked) and
    # 20-40 ms a fast tick (the 250 Hz loop stalled up to 0.4 s). Over budget the QP counts as failed: a build runs
    # the previous plan (max_failures), a fast tick the plan in force
    build_time_limit_ms: float = 0.0          # config/mpc.yaml sets the node's
    fast_time_limit_ms: float = 0.0

    # Task weights (used by the caller to build the tracking terms)
    w_position: float = 1000.0
    # Position weight per step: w_position where the task stops (|v| ≪ stop_speed: pick, place,
    # home), down to transit_scale·w_position where it moves faster. v is the task's own speed
    # (the preview's over the clock rate). transit_scale 1 = the same weight at every step
    transit_scale: float = 1.0
    stop_speed: float = 0.05      # [m/s]
    w_orientation: float = 300.0
    # [rad] cap on the orientation error in the tracking term (0 = none): a tilt is pulled back
    # as if it were at most rot_err_max, so the restoring pull stays bounded after a dodge
    rot_err_max: float = 0.0
    # [m/s] the lag behind the timed reference shrinks by at most this (0 = no limit): after a dodge the
    # reference can be 0.4-0.6 m ahead, and the plan chased it with the joints at their speed cap (real
    # run C2: 0.82 rad/s p95). A cap on the error itself did not help: the Gauss-Newton target sits that
    # far beyond the previous plan, which already moves, so the speed still built up to the cap
    rejoin_speed: float = 0.0
    w_posture: float = 1.0

    # Weights of the terms built here
    w_velocity: float = 0.1       # ‖q̇_k‖²
    w_accel: float = 0.01         # ‖u_k‖²
    w_jerk: float = 1e-4          # ‖(u_k − u_{k−1}) / dt‖²
    w_terminal: float = 10.0      # ‖q̇_N‖² with terminal == 'soft'

    # Shield-aware MPC (2/12/2026, utils/shield_rows.py): up to shield_rows rows of the CBF behind the MPC on u_0,
    #   âᵀu_0 + s_g ≥ (−h_base − γ·aᵀq̇_0)/‖a‖,  â = a/‖a‖  (set_shield_rows)
    # one slack per row family g (as the CBF's), priced shield_slack_linear (L1) + shield_slack_quadratic.
    # 0 = no block and no columns: the QP is the one without it.
    shield_rows: int = 0
    shield_slack_linear: float = 5e4    # [cost per m/s²]
    shield_slack_quadratic: float = 3e5


@dataclass
class MPCDiagnostics:
    """What one solve did: published as franka_msgs/MpcDiagnostics (human_utils.mpc_diagnostics_msg)
    for the CSV, summarised once a second in the terminal (logging_utils.format_mpc_summary)."""
    status: str = ''
    solved: bool = False
    iterations: int = 0
    solve_time_ms: float = float('nan')
    cost: float = float('nan')            # ½zᵀPz + qᵀz at the solution (no constant term)
    human_rows: int = 0                   # human rows in use this cycle (the others are padding)
    human_binding: int = 0                # of those, at their bound or violated
    human_clearance: float = float('nan') # [m] min over rows of d_lin + T·ḣ − (d_safe + δ + m); < 0 = slack used
    max_slack: float = 0.0                # [m]
    accel_saturation: float = 0.0         # fraction of the planned q̈ at the q̈ box
    # Continuity between successive plans (16/11/2026): the jerks felt on the robot were q̈ steps of the
    # QP between ticks, not the servo's
    input_step: float = float('nan')      # [rad/s²] |u_0 − u_prev|∞: the step of the command in force
    plan_change: float = float('nan')     # [rad/s²] |U − Ū|∞: how far the plan moved from the shifted previous one
    # The same on the plan the robot follows (5/12/2026): plan_change counts every input of every branch, so with
    # branches a branch that is not executed re-planning showed up as a jump of the plan. Not in MpcDiagnostics.msg
    plan_change_lead: float = float('nan')   # [rad/s²] over the lead branch's inputs (common ones + its own)
    plan_change_head: float = float('nan')   # [rad/s²] over its first `branch_step` (settings) inputs: the part
                                             # that is common with branches, comparable between 1 and M branches
    # For the a-posteriori checks (analysis/mpc_analysis.py): the optimal cost V and two of its parts
    cost_full: float = float('nan')       # V = cost + the constant term (≥ 0): comparable across cycles
    stage_cost: float = float('nan')      # ℓ(x_0, u_0): the terms of step 1 (q_1, q̇_1, u_0, u_0 − u_prev, s_1)
    terminal_cost: float = float('nan')   # w_terminal·‖q̇_N‖² (terminal 'soft'), included in cost_full
    # Largest |multiplier| per row family: how much V would drop per unit the bound gave way
    lambda_human: float = float('nan')    # [cost/m] unscaled: the L1 penalty is exact while < slack_linear
    lambda_accel: float = float('nan')    # [cost/(rad/s²)] q̈ box (and trust region)
    lambda_position: float = float('nan') # [cost/rad] joint position limits
    lambda_velocity: float = float('nan') # [cost/(rad/s)] joint velocity limits


class MPCProblem:
    """Builds and solves the MPC QP of one cycle (real-time iteration: one QP per cycle)."""

    def __init__(self, settings: MPCSettings, q_min, q_max, qdot_max, qddot_max):
        self.cfg = settings
        self.dt = float(settings.dt)
        self.n_steps = int(settings.n_steps)
        self.n_joints = NUM_JOINTS
        self.n_pairs = int(settings.pairs_per_step)
        if settings.terminal not in ('soft', 'hard', 'none'):
            raise ValueError("terminal must be 'soft', 'hard' or 'none'")
        self.n_branches = int(settings.n_branches)
        self.branch_step = int(settings.branch_step) if self.n_branches > 1 else self.n_steps
        if self.n_branches < 1 or not 1 <= self.branch_step <= self.n_steps:
            raise ValueError('n_branches must be ≥ 1, and branch_step in 1..n_steps')

        self.q_min = self._joint_vector(q_min, 'q_min')
        self.q_max = self._joint_vector(q_max, 'q_max')
        self.qdot_max = self._joint_vector(qdot_max, 'qdot_max')
        self.qddot_max = self._joint_vector(qddot_max, 'qddot_max')

        # Sizes and column layout of z = (U, s)
        N, n, K, M, k_b = self.n_steps, self.n_joints, self.n_pairs, self.n_branches, self.branch_step
        self.nu = n * (k_b + M * (N - k_b))
        # The nodes of the tree, (step k, branch): the common steps once, the later ones per branch
        self.nodes = [(k, i) for k in range(1, N + 1) for i in (range(M) if k > k_b else (0,))]
        self.node_index = {node: row for row, node in enumerate(self.nodes)}
        self.n_table = int(settings.table_points)
        if self.n_table < 0:
            raise ValueError('table_points must be ≥ 0')
        self.n_speed = int(settings.speed_points)
        if self.n_speed < 0:
            raise ValueError('speed_points must be ≥ 0')
        self.n_ws = 3 * int(settings.workspace_points) if settings.workspace_rows else 0   # rows per node
        self.ns_human = K * N * M
        self.is_table = self.nu + self.ns_human                      # first table slack column
        self.is_speed = self.is_table + (len(self.nodes) if self.n_table else 0)
        self.is_ws = self.is_speed + (len(self.nodes) if self.n_speed else 0)
        self.n_sc = int(settings.sc_rows)
        if self.n_sc < 0:
            raise ValueError('sc_rows must be ≥ 0')
        self.is_sc = self.is_ws + (len(self.nodes) if self.n_ws else 0)
        self.n_sing = 2 if settings.sing_rows else 0                    # rows per node: shoulder, wrist
        self.is_sing = self.is_sc + (len(self.nodes) if self.n_sc else 0)
        self.n_slew = n if settings.slew_max > 0.0 else 0               # one slack per joint
        self.is_slew = self.is_sing + (len(self.nodes) if self.n_sing else 0)
        # The CBF's rows on u_0 (shield_rows): one slack per family, after every other column (none when off)
        self.n_shield = int(settings.shield_rows)
        if self.n_shield < 0:
            raise ValueError('shield_rows must be ≥ 0')
        self.n_shield_slack = SHIELD_FAMILIES if self.n_shield else 0
        self.is_shield = self.is_slew + self.n_slew
        self.ns = self.is_shield - self.nu + self.n_shield_slack
        self.nz = self.nu + self.ns
        self.iU = slice(0, self.nu)
        self.iS = slice(self.nu, self.nz)
        self.iS_human = slice(self.nu, self.nu + self.ns_human)
        # inputs[i, k]: the 7 columns of U that hold u_k of branch i
        self.inputs = np.empty((M, N, n), dtype=int)
        for i in range(M):
            for k in range(N):
                first = k if k < k_b else k_b + i * (N - k_b) + (k - k_b)
                self.inputs[i, k] = n * first + np.arange(n)

        self.A_dyn, self.B_dyn = self.get_system_matrices()
        # G[k-1], V[k-1] map a branch's input sequence to q_k, q̇_k (k = 1..N), each (7, 7N)
        self.G, self.V = self._build_prediction_matrices()
        self.rows = self._row_layout()
        self.human_blocks = [b for b in ('human', 'lookahead') if b in self.rows]
        self.n_rows = max(r.stop for r in self.rows.values())
        self._A_pattern = self._build_patterns()

        # Per-cycle data, reset by begin_cycle and filled by the set_/add_ methods
        self.q0 = np.zeros(n)
        self.qd0 = np.zeros(n)
        self.u_prev = np.zeros(n)
        self.q_free = np.zeros((N, n))
        self.qd_free = np.zeros((N, n))
        self.u_brake = np.zeros((N, n))           # the hardest braking of this cycle (braking_profile)
        self.weights = np.full(M, 1.0 / M)        # π_i, the probability of each branch
        self.lead_branch: Optional[int] = None   # set by the caller (utils/branch_weights.py): the branch the plan
                                                  # follows, instead of the largest weight
        self.H = np.zeros((self.nz, self.nz))     # full symmetric Hessian, P = triu(H)
        self.g = np.zeros(self.nz)
        self.A = np.zeros((self.n_rows, self.nz))  # dense; its CSC values travel to the fast ticks (transfer_state)
        self.l = np.zeros(self.n_rows)
        self.u = np.zeros(self.n_rows)
        self.cost_constant = 0.0                  # Σ cᵀWc of the cost terms: the solver does without it
        self._stage_terms = []                    # (M, c, W) of step 1's terms, see _add_quadratic
        self._terminal_terms = []

        self._human_scale = np.ones((len(self.human_blocks), self.ns_human))   # row scaling, see set_human_rows
        self.shield_in_use = 0                    # shield rows set this cycle (set_shield_rows)
        self.sing_in_use = 0                      # singularity rows set this cycle (set_sing_row)
        # Fresh distances on the fast ticks (3/12/2026, set_fresh_offsets): the lower bounds of the human rows moved by
        # what a newer measurement of the obstacle says, on top of refresh()'s state terms. Reset by begin_cycle
        self.l_fresh = np.zeros(self.n_rows)
        self.fresh = None                         # the caller's record of which rows can be refreshed (travels along)
        self.u0_box = None                        # (lo, hi) of u_0 on top of the box (the shield's slew box), or None

        # Fast re-solve (refresh): with the linearisation of this cycle fixed, g, l and u are affine in the state
        # x = (q_0, q̇_0, u_prev) and in the TCP target of each step, H and A do not depend on them. Every cost term
        # and row records here how it moves with them, so refresh() rebuilds g, l, u with two products
        self.n_x = 3 * n
        self.dg = np.zeros((self.nz, self.n_x))          # ∂g/∂x
        self.dl = np.zeros((self.n_rows, self.n_x))      # ∂l/∂x (finite bounds only)
        self.du = np.zeros((self.n_rows, self.n_x))      # ∂u/∂x
        self.dg_target = np.zeros((self.nz, N, 3))       # ∂g/∂(TCP target of step k)
        # ∂g/∂t, ∂l/∂t of the rows of MOVING obstacles (19/11/2026): a fast re-solve Δt after the build plans its nodes
        # Δt later, where a sphere / depth point moving at v is n̂ᵀv·Δt closer (set_human_rows d_rate)
        self.g_t = np.zeros(self.nz)
        self.dl_t = np.zeros(self.n_rows)
        self.x_ref = np.zeros(self.n_x)
        self.target_ref = np.zeros((N, 3))
        I, Z = np.eye(n), np.zeros((n, n))
        # q_free,k = q_0 + k·dt·q̇_0, qd_free,k = q̇_0: their derivatives in x, per step k = 1..N
        self._Dq = np.array([np.hstack((I, (k + 1) * self.dt * I, Z)) for k in range(N)])
        self._Dqd = np.hstack((Z, I, Z))
        self._Du = np.hstack((Z, Z, I))
        self._snapshot = None                            # (g, l, u) of the full build, taken by the first refresh
        self.fast = False                                # True after refresh(): the diagnostics skip the cost parts
        self._daqp_model = None                   # daqp.Model of the fast re-solves (fast_hot_start)
        self._build_lam = None                    # the last build's multipliers: the next build's warm start
        self._hot_lam = None                      # the last fast tick's: the start of a workspace set up again
        self.build_time_scale = 1.0               # × build_time_limit_ms for this build (the caller's, after failures)
        self._daqp_sense = None
        self.diag = MPCDiagnostics()

    @property
    def status(self) -> str:
        return self.diag.status

    @property
    def solve_time_ms(self) -> float:
        return self.diag.solve_time_ms

    # ── Dynamics ────────────────────────────────────────────────────────────

    def _joint_vector(self, value, name: str) -> np.ndarray:
        v = np.asarray(value, dtype=np.float64).ravel()
        if v.shape != (self.n_joints,):
            raise ValueError(f'{name} must have {self.n_joints} entries, got {v.shape}')
        return v

    def get_system_matrices(self) -> Tuple[np.ndarray, np.ndarray]:
        """Exact zero-order-hold discretisation of q̈ = u: x_{k+1} = A x_k + B u_k."""
        n, dt = self.n_joints, self.dt
        I, Z = np.eye(n), np.zeros((n, n))
        A = np.block([[I, dt * I], [Z, I]])
        B = np.vstack([0.5 * dt ** 2 * I, dt * I])
        return A, B

    def rollout(self, q0, qd0, U) -> Tuple[np.ndarray, np.ndarray]:
        """Step-by-step simulation of the horizon: (q_1..q_N, q̇_1..q̇_N), each (N, 7).

        It does not use G and V, so it is the reference to test them against
        (and the way to get q̄_k from a shifted plan Ū).
        """
        n = self.n_joints
        U = np.asarray(U, dtype=np.float64).reshape(self.n_steps, n)
        x = np.concatenate([np.asarray(q0, dtype=np.float64), np.asarray(qd0, dtype=np.float64)])
        q = np.empty((self.n_steps, n))
        qd = np.empty((self.n_steps, n))
        for k in range(self.n_steps):
            x = self.A_dyn @ x + self.B_dyn @ U[k]
            q[k], qd[k] = x[:n], x[n:]
        return q, qd

    def _build_prediction_matrices(self) -> Tuple[np.ndarray, np.ndarray]:
        """G, V of shape (N, 7, 7N): q_k = q_free,k + G[k-1] U, q̇_k = qd_free,k + V[k-1] U,
        with U one branch's input sequence."""
        G = np.zeros((self.n_steps, self.n_joints, self.n_joints * self.n_steps))
        V = np.zeros((self.n_steps, self.n_joints, self.n_joints * self.n_steps))
        for k in range(self.n_steps):
            step = k + 1  # G[k], V[k] map U to q_{k+1}, q̇_{k+1}
            for i in range(self.n_steps):
                if i < step:
                    G[k, :, self.n_joints*i:self.n_joints*(i+1)] = self.dt ** 2 * (step-i-0.5) * np.eye(self.n_joints)
                    V[k, :, self.n_joints*i:self.n_joints*(i+1)] = self.dt * np.eye(self.n_joints)
        return G, V

    def free_response(self, q0, qd0) -> Tuple[np.ndarray, np.ndarray]:
        """(q_free, qd_free), each (N, 7): the horizon with U = 0."""
        q_free = np.zeros((self.n_steps, self.n_joints))
        qd_free = np.zeros((self.n_steps, self.n_joints))
        for k in range(self.n_steps):
            step = k + 1  # q_free[k], qd_free[k] are the free response at step k+1
            q_free[k] = q0 + step * self.dt * qd0
            qd_free[k] = qd0
        return q_free, qd_free

    def shift_plan(self, U, steps: float = 1.0) -> np.ndarray:
        """Previous solution moved one step forward: Ū = (u_1, ..., u_{N-1}, u_{N-1}), per branch.
        The common inputs are taken from the most probable branch (written last).
        steps in [0, 1]: a fraction of a step (the fast re-solve), u_k → (1 − steps)·u_k + steps·u_{k+1}."""
        plans = np.asarray(U, dtype=np.float64)[self.inputs]
        shifted = np.concatenate((plans[:, 1:], plans[:, -1:]), axis=1)
        steps = float(np.clip(steps, 0.0, 1.0))
        if steps < 1.0:
            shifted = (1.0 - steps) * plans + steps * shifted
        out = np.empty(self.nu)
        order = list(np.argsort(self.weights))
        if self.lead_branch is not None:       # the lead's common inputs, written last, are the ones kept
            lead = self.most_probable_branch
            order = [i for i in order if i != lead] + [lead]
        for i in order:
            out[self.inputs[i].ravel()] = shifted[i].ravel()
        return out

    def branch_sequence(self, U, branch: int) -> np.ndarray:
        """The input sequence (7N,) of a branch: what rollout() takes."""
        return np.asarray(U, dtype=np.float64)[self.inputs[branch].ravel()]

    @property
    def most_probable_branch(self) -> int:
        if self.lead_branch is not None and 0 <= self.lead_branch < self.n_branches:
            return int(self.lead_branch)
        return int(np.argmax(self.weights))

    def _row_layout(self) -> dict:
        """Row slices of A, in the order of the module docstring."""
        n = self.n_joints
        sizes = [('u', self.nu), ('s', self.ns), ('q', n * len(self.nodes)), ('qd', n * len(self.nodes)),
                 ('stop', n * len(self.nodes))]
        if self.cfg.terminal == 'hard':
            sizes.append(('term', n * self.n_branches))
        sizes.append(('human', self.ns_human))
        if self.cfg.human_lookahead_s > 0.0:
            sizes.append(('lookahead', self.ns_human))
        if self.n_table:
            sizes.append(('table', self.n_table * len(self.nodes)))
        if self.n_speed:
            sizes.append(('speed', self.n_speed * len(self.nodes)))
        if self.n_ws:
            sizes.append(('ws', self.n_ws * len(self.nodes)))
        if self.n_sc:
            sizes.append(('sc', self.n_sc * len(self.nodes)))
        if self.n_sing:
            sizes.append(('sing', self.n_sing * len(self.nodes)))
        if self.n_slew:
            sizes.append(('slew', 2 * self.n_slew))
        if self.n_shield:
            sizes.append(('shield', self.n_shield))
        rows, start = {}, 0
        for name, size in sizes:
            rows[name] = slice(start, start + size)
            start += size
        return rows

    def _build_patterns(self):
        """CSC sparsity of A: every entry that can EVER be non-zero. Built once: transfer_state sends only the
        values at these positions (csc_values)."""
        R, n, K = self.rows, self.n_joints, self.n_pairs
        a_mask = np.zeros((self.n_rows, self.nz), dtype=bool)
        a_mask[R['u'], self.iU] = np.eye(self.nu, dtype=bool)
        a_mask[R['s'], self.iS] = np.eye(self.ns, dtype=bool)
        for block in ('q', 'qd', 'stop'):
            for row, (k, i) in enumerate(self.nodes):
                # q_k and q̇_k depend on the inputs before step k, and each joint on its own only
                for joint in range(n):
                    a_mask[R[block].start + n * row + joint, self.inputs[i, :k, joint]] = True
        if 'term' in R:
            for i in range(self.n_branches):
                for joint in range(n):
                    a_mask[R['term'].start + n * i + joint, self.inputs[i, :, joint]] = True
        for block in self.human_blocks:
            a_mask[R[block], self.iS_human] = np.eye(self.ns_human, dtype=bool)
            for i in range(self.n_branches):
                for k in range(1, self.n_steps + 1):
                    # A human row of step k depends on the inputs before it, like q_k and q̇_k
                    first = R[block].start + self._human_index(k, i)
                    a_mask[first:first + K, self.inputs[i, :k].ravel()] = True
        if 'table' in R:
            for row, (k, i) in enumerate(self.nodes):
                first = R['table'].start + self.n_table * row
                a_mask[first:first + self.n_table, self.inputs[i, :k].ravel()] = True
                a_mask[first:first + self.n_table, self.is_table + row] = True
        if 'speed' in R:
            for row, (k, i) in enumerate(self.nodes):
                first = R['speed'].start + self.n_speed * row
                a_mask[first:first + self.n_speed, self.inputs[i, :k].ravel()] = True
                a_mask[first:first + self.n_speed, self.is_speed + row] = True
        if 'ws' in R:
            for row, (k, i) in enumerate(self.nodes):
                first = R['ws'].start + self.n_ws * row
                a_mask[first:first + self.n_ws, self.inputs[i, :k].ravel()] = True
                a_mask[first:first + self.n_ws, self.is_ws + row] = True
        if 'sc' in R:
            for row, (k, i) in enumerate(self.nodes):
                first = R['sc'].start + self.n_sc * row
                a_mask[first:first + self.n_sc, self.inputs[i, :k].ravel()] = True
                a_mask[first:first + self.n_sc, self.is_sc + row] = True
        if 'sing' in R:
            for row, (k, i) in enumerate(self.nodes):
                first = R['sing'].start + self.n_sing * row
                a_mask[first:first + self.n_sing, self.inputs[i, :k].ravel()] = True
                a_mask[first:first + self.n_sing, self.is_sing + row] = True
        if 'slew' in R:
            for side in range(2):
                for joint in range(n):
                    a_mask[R['slew'].start + side * n + joint, [self.inputs[0, 0, joint], self.is_slew + joint]] = True
        if 'shield' in R:
            # u_0 and any family's slack (the family of a row changes from cycle to cycle)
            a_mask[R['shield'], self.inputs[0, 0, 0]:self.inputs[0, 0, -1] + 1] = True
            a_mask[R['shield'], self.is_shield:self.is_shield + self.n_shield_slack] = True

        return csc_pattern(a_mask)

    # ── One cycle ───────────────────────────────────────────────────────────

    def begin_cycle(self, q0, qd0, u_prev, weights=None, tick: Optional[float] = None) -> None:
        """Start a new QP from the state where the plan starts and the q̈ in force then (u_prev:
        the jerk term's starting point). weights: π_i of each branch, default all equal.
        tick: how long u_0 stays in force before the next solve, for the slew rows (default dt; the fast
        re-solve's period when it runs)."""
        self.q0 = self._joint_vector(q0, 'q0')
        self.qd0 = self._joint_vector(qd0, 'qd0')
        self.u_prev = self._joint_vector(u_prev, 'u_prev')
        self.weights = (np.full(self.n_branches, 1.0 / self.n_branches) if weights is None
                        else np.asarray(weights, dtype=np.float64))
        self.q_free, self.qd_free = self.free_response(self.q0, self.qd0)
        self.H[:] = 0.0
        self.g[:] = 0.0
        self.A[:] = 0.0
        self.dg[:] = 0.0
        self.dl[:] = 0.0
        self.du[:] = 0.0
        self.dg_target[:] = 0.0
        self.g_t[:] = 0.0
        self.dl_t[:] = 0.0
        self.x_ref = np.concatenate((self.q0, self.qd0, self.u_prev))
        self.target_ref[:] = 0.0
        self._snapshot, self.fast = None, False
        self.l_fresh = np.zeros(self.n_rows)
        self.fresh = None
        self._daqp_model, self._daqp_sense = None, None     # a new H and A: the fast ticks set it up again
        self._hot_lam = None
        self.cost_constant = 0.0
        self._stage_terms, self._terminal_terms = [], []
        self._add_regularisation(tick)
        self._set_limit_rows()
        self._reset_human_rows()
        self._reset_table_rows()
        self._reset_speed_rows()
        self._reset_workspace_rows()
        self._reset_shield_rows()
        self._reset_sc_rows()
        self._reset_sing_rows()
        self._set_slew_rows(tick)

    def _add_quadratic(self, M, c, W, cols, part: Optional[list] = None, dc=None, dtarget=None, dct=None,
                       hessian: bool = True) -> None:
        """Add ‖M U[cols] - c‖²_W to the cost: H[cols, cols] += 2 MᵀWM, g[cols] -= 2 MᵀWc, cost_constant += cᵀWc.
        M only spans the columns of U it depends on, so a branch costs no more than a plan.
        W: matrix or scalar. part: a list that also keeps (M, c, W, cols), so the diagnostics can
        evaluate that share of the cost at the solution (stage and terminal cost).
        dc (len(c), 3·7): ∂c/∂x of a c that moves with the state; dtarget (k, ∂c/∂target_k (len(c), 3)):
        of one that moves with the TCP target of step k (refresh); dct (len(c),): ∂c/∂t of a moving obstacle's term."""
        MtW = W * M.T if np.ndim(W) == 0 else M.T @ W
        cols = _as_slice(cols)      # contiguous columns (one branch): a view, not a fancy-index copy
        if not hessian:
            pass                    # H's share already in place (the cached regularisation)
        elif isinstance(cols, slice):
            self.H[cols, cols] += 2.0 * MtW @ M
        else:
            self.H[np.ix_(cols, cols)] += 2.0 * MtW @ M
        self.g[cols] -= 2.0 * MtW @ c
        if dc is not None:
            self.dg[cols] -= 2.0 * MtW @ dc
        if dtarget is not None:
            k, D = dtarget
            self.dg_target[cols, k - 1] -= 2.0 * MtW @ D
        if dct is not None:
            self.g_t[cols] -= 2.0 * MtW @ dct
        self.cost_constant += float(c @ (W * c if np.ndim(W) == 0 else W @ c))
        if part is not None:
            part.append((M, c, W, cols))

    def _step_branches(self, k: int) -> list:
        """(branch, weight) of the cost terms of step k: a common step counts once, in full."""
        return [(0, 1.0)] if k <= self.branch_step else list(enumerate(self.weights))

    def add_tracking_term(self, k: int, C, r, W, target=None, d_target=None) -> None:
        """Add ‖C·q_k - r‖²_W to the cost, k = 1..N.

        Every task term the node needs has this form:
            joint target       C = I_7,  r = q_ref,k
            posture            C = I_7,  r = q_home,             W = w_posture·I
            TCP position       C = J_v(q̄_k),  r = p_ref,k - p(q̄_k) + J_v(q̄_k) q̄_k
            TCP orientation    C = -J_ω(q̄_k), r = -e_R(q̄_k) - J_ω(q̄_k) q̄_k,
                               with e_R = log(R_d R(q̄_k)ᵀ)^v as in the commander
        (the last two are the Gauss-Newton linearisation around q̄_k).

        With q_k = q_free,k + G_k U the residual is (C G_k) U - (r - C q_free,k).
        H stays constant only with C constant (joint target, posture); with the TCP
        terms it changes every cycle, which solve() handles (update of Px).

        target (3,), d_target (len(r), 3): the TCP target r was built from and ∂r/∂target ([I; 0] for the
        position term), so refresh() can move r with a resampled reference.
        """
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        C = np.atleast_2d(np.asarray(C, dtype=np.float64))
        r = np.asarray(r, dtype=np.float64)
        M = C @ self.G[k - 1][:, :self.n_joints * k]
        dtarget = None
        if target is not None:
            self.target_ref[k - 1] = np.asarray(target, dtype=np.float64)
            dtarget = (k, np.asarray(d_target, dtype=np.float64))
        for branch, weight in self._step_branches(k):
            self._add_quadratic(M, r - C @ self.q_free[k - 1], weight * np.asarray(W, dtype=np.float64),
                                self.inputs[branch, :k].ravel(), self._stage_terms if k == 1 else None,
                                dc=-C @ self._Dq[k - 1], dtarget=dtarget)

    def _add_regularisation(self, tick: Optional[float] = None) -> None:
        """Velocity, effort, jerk, soft terminal stop and slack penalties.

            ‖q̇_k‖² w_velocity, k = 1..N        with q̇_k = qd_free,k + V_k U
            ‖q̇_N‖² w_terminal                  only with terminal == 'soft'
            ‖u_k‖² w_accel
            ‖(DU - c)/dt‖² w_jerk               c = (u_prev, 0, ..., 0)
            ρ·1ᵀs + ½σ‖s‖²
        With w_accel > 0 the Hessian is positive definite: the solution is unique.
        tick (the fast re-solve): u_0 − u_prev is one tick's step, not one dt's, so its weight is w_jerk/(dt·tick):
        a change spread over the ticks of a step then costs what one step of it costs at dt, as in continuous time
        (∫ u̇² ≈ Σ Δu²/τ). With the dt weight, 12 small steps cost 12 times less than the same change in one.
        """
        cfg, n = self.cfg, self.n_joints
        # Its Hessian depends on the weights and the tick only: built once per (tick, branch weights) and copied in
        # (2/12/2026: ~1 ms of the build); the cost vector, which moves with the state, is computed every cycle
        # by the same operations as before, so H, g and the plan are bit-identical
        key = (tick, tuple(np.round(self.weights, 12)))
        cached = self._reg_cache.get(key) if getattr(self, '_reg_cache', None) is not None else None
        if cached is not None:
            self.H[:] = cached
        hess = cached is None
        for k in range(1, self.n_steps + 1):
            for branch, weight in self._step_branches(k):
                self._add_quadratic(self.V[k - 1][:, :n * k], -self.qd_free[k - 1], weight * cfg.w_velocity,
                                    self.inputs[branch, :k].ravel(), self._stage_terms if k == 1 else None,
                                    dc=-self._Dqd, hessian=hess)
        if cfg.terminal == 'soft':
            for branch, weight in enumerate(self.weights):
                self._add_quadratic(self.V[-1], -self.qd_free[-1], weight * cfg.w_terminal,
                                    self.inputs[branch].ravel(), self._terminal_terms, dc=-self._Dqd,
                                    hessian=hess)
        # Effort and jerk per input: u_k and u_k − u_{k-1} of the common inputs once, of the others per branch
        step = np.hstack((np.eye(n), -np.eye(n)))
        w_jerk = cfg.w_jerk / self.dt ** 2
        for k in range(self.n_steps):
            for branch, weight in self._step_branches(k + 1):
                if hess:
                    self.H[self.inputs[branch, k], self.inputs[branch, k]] += 2.0 * weight * cfg.w_accel
                if k == 0:
                    w_first = w_jerk if tick is None else cfg.w_jerk / (self.dt * tick)
                    self._add_quadratic(np.eye(n), self.u_prev, w_first, self.inputs[0, 0], self._stage_terms,
                                        dc=self._Du, hessian=hess)
                elif hess:          # c = 0: only H gets anything
                    self._add_quadratic(step, np.zeros(n), weight * w_jerk,
                                        np.concatenate((self.inputs[branch, k], self.inputs[branch, k - 1])))
        # Step 1's share of the effort (the jerk's is kept above)
        self._stage_terms.append((np.eye(n), np.zeros(n), cfg.w_accel, self.inputs[0, 0]))
        if hess:
            self.H[self.iS, self.iS] += cfg.slack_quadratic * np.eye(self.ns)
        self.g[self.iS] += cfg.slack_linear
        for scale, first, count in ((cfg.slack_scale_ws, self.is_ws, len(self.nodes) if self.n_ws else 0),
                                    (cfg.slack_scale_sc, self.is_sc, len(self.nodes) if self.n_sc else 0),
                                    (cfg.slack_scale_sing, self.is_sing, len(self.nodes) if self.n_sing else 0)):
            if count and scale != 1.0:        # the box and the arm's own links: a higher price than a person
                cols = np.arange(first, first + count)
                if hess:
                    self.H[cols, cols] += (scale - 1.0) * cfg.slack_quadratic
                self.g[cols] += (scale - 1.0) * cfg.slack_linear
        if self.n_slew:                       # the slew slacks have their own, lower price
            cols = np.arange(self.is_slew, self.is_slew + self.n_slew)
            if hess:
                self.H[cols, cols] += cfg.slack_slew_quadratic - cfg.slack_quadratic
            self.g[cols] += cfg.slack_slew - cfg.slack_linear
        if self.n_shield_slack:               # the shield's families: their own price
            cols = np.arange(self.is_shield, self.is_shield + self.n_shield_slack)
            if hess:
                self.H[cols, cols] += cfg.shield_slack_quadratic - cfg.slack_quadratic
            self.g[cols] += cfg.shield_slack_linear - cfg.slack_linear
        if hess:
            if getattr(self, '_reg_cache', None) is None:
                self._reg_cache = {}
            self._reg_cache[key] = self.H.copy()

    def braking_profile(self) -> Tuple[np.ndarray, np.ndarray]:
        """(q_b, q̇_b), each (N, 7): the hardest braking from (q_0, q̇_0), u_k = clip(−q̇_k/dt, ±q̈_max),
        on the same exact discretisation as the plan. Every joint stops as soon as it can and then holds:
        no plan gets closer to a limit the joint is heading for, so wherever even this one crosses a
        limit the crossing cannot be avoided, and the limit rows are relaxed to it there (only there).
        """
        q, qd = self.q0.copy(), self.qd0.copy()
        q_b = np.empty((self.n_steps, self.n_joints))
        qd_b = np.empty((self.n_steps, self.n_joints))
        self.u_brake = np.empty((self.n_steps, self.n_joints))
        for k in range(self.n_steps):
            u = np.clip(-qd / self.dt, -self.qddot_max, self.qddot_max)
            q = q + self.dt * qd + 0.5 * self.dt ** 2 * u
            qd = qd + self.dt * u
            q_b[k], qd_b[k], self.u_brake[k] = q, qd, u
        return q_b, qd_b

    def _set_limit_rows(self) -> None:
        """Rows 'u', 's', 'q', 'qd', 'stop' (and 'term') of A with their bounds; 'u' is bounded in solve().
            'q'    lo_k − q_free,k                 ≤ G_k U          ≤  hi_k − q_free,k
            'qd'   -v_max,k − qd_free,k            ≤ V_k U          ≤  v_max,k − qd_free,k
            'stop' los_k − q_free,k − c·qd_free,k  ≤ (G_k + c V_k) U ≤  his_k − q_free,k − c·qd_free,k
            'term' V_N U = q̇_b,N − qd_free,N   (l = u; q̇_b,N = 0 whenever the joint can stop by N)
        with lo = q_min + margin, hi = q_max − margin and v_max,k = max(qdot_scale·q̇_max, |q̇_0| − k·dt·q̈_max).

        'stop' keeps the arm, at every step, where it can still stop inside the limits: heading for one at q̇_k it must
        be c·|q̇_k| inside it, c = max(v_max,1 / q̈_max, dt/2) per joint. That bounds the stopping distance, the motion
        BETWEEN samples (a joint can peak past q_k only if q̇ reverses inside the step, by less than |q̇_k|·dt/2), and is
        kept from cycle to cycle by the hardest braking. So while the arm follows the plan the limits hold in
        continuous time. Only an unforeseen state (the CBF's q̈, a hand on the arm, a restart) can make a limit
        unavoidable: then the rows are relaxed to the hardest braking (braking_profile), only where it crosses them,
        lo_k = min(q_min + margin, q_b,k), hi_k = max(q_max − margin, q_b,k), the same for 'stop' with
        q_b,k + c·q̇_b,k: the plan must brake at least that hard.
        """
        cfg, R, n = self.cfg, self.rows, self.n_joints
        self.A[R['u'], self.iU] = np.eye(self.nu)
        self.A[R['s'], self.iS] = np.eye(self.ns)
        self.l[R['s']], self.u[R['s']] = 0.0, np.inf

        v_max_1 = np.maximum(cfg.qdot_scale * self.qdot_max, np.abs(self.qd0) - self.dt * self.qddot_max)
        c = np.maximum(v_max_1 / self.qddot_max, 0.5 * self.dt)
        steps = np.array([k for k, _ in self.nodes])
        for row, (k, branch) in enumerate(self.nodes):
            cols = self.inputs[branch, :k].ravel()
            rows = range(n * row, n * row + n)
            G, V = self.G[k - 1][:, :n * k], self.V[k - 1][:, :n * k]
            self.A[np.ix_([R['q'].start + r for r in rows], cols)] = G
            self.A[np.ix_([R['qd'].start + r for r in rows], cols)] = V
            self.A[np.ix_([R['stop'].start + r for r in rows], cols)] = G + c[:, None] * V
        self._limit_c, self._limit_steps = c, steps
        # refresh: the derivatives below move the bounds with the free motion; refresh then sets them exactly
        # (_limit_bounds at its state, the braking relaxation included)
        Dq = self._Dq[steps - 1].reshape(-1, self.n_x)              # (nodes·7, 3·7)
        Dqd = np.tile(self._Dqd, (len(steps), 1))
        self.dl[R['q']] = self.du[R['q']] = -Dq
        self.dl[R['qd']] = self.du[R['qd']] = -Dqd
        self.dl[R['stop']] = self.du[R['stop']] = -(Dq + np.tile(c, len(steps))[:, None] * Dqd)
        if 'term' in R:
            for branch in range(self.n_branches):
                first = R['term'].start + n * branch
                self.A[np.ix_(range(first, first + n), self.inputs[branch].ravel())] = self.V[-1]
                self.dl[first:first + n] = self.du[first:first + n] = -self._Dqd
        self._limit_bounds()

    def _limit_bounds(self) -> None:
        """The bounds of 'q', 'qd', 'stop' (and 'term') at the current state (q_free, q̇_free, the braking profile), at
        every build and every fast tick (refresh): with the build's relaxation kept, a tick whose state had moved toward
        a limit (the CBF pushing joints there) became primal infeasible."""
        cfg, R, n = self.cfg, self.rows, self.n_joints
        c, steps = self._limit_c, self._limit_steps
        q_b, qd_b = self.braking_profile()
        lo, hi = self.q_min + cfg.joint_margin, self.q_max - cfg.joint_margin
        q_free, qd_free = self.q_free[steps - 1], self.qd_free[steps - 1]
        q_b, qd_b_nodes = q_b[steps - 1], qd_b[steps - 1]
        self.l[R['q']] = (np.minimum(lo, q_b) - q_free).ravel()
        self.u[R['q']] = (np.maximum(hi, q_b) - q_free).ravel()
        reachable = np.abs(self.qd0) - steps[:, None] * self.dt * self.qddot_max
        v_max = np.maximum(cfg.qdot_scale * self.qdot_max, reachable)
        self.l[R['qd']] = (-v_max - qd_free).ravel()
        self.u[R['qd']] = (v_max - qd_free).ravel()
        g_free, g_b = q_free + c * qd_free, q_b + c * qd_b_nodes
        self.l[R['stop']] = (np.minimum(lo, g_b) - g_free).ravel()
        self.u[R['stop']] = (np.maximum(hi, g_b) - g_free).ravel()
        if 'term' in R:
            for branch in range(self.n_branches):
                first = R['term'].start + n * branch
                self.l[first:first + n] = self.u[first:first + n] = qd_b[-1] - self.qd_free[-1]

    def _reset_human_rows(self) -> None:
        """Every human row starts inert: a = 0, lower bound -inf, the slack coefficient kept."""
        for block in self.human_blocks:
            R = self.rows[block]
            self.A[R, self.iU] = 0.0
            self.A[R, self.iS_human] = np.eye(self.ns_human)
            self.l[R], self.u[R] = -np.inf, np.inf
        self._human_scale[:] = 1.0

    def _reset_table_rows(self) -> None:
        """Every table row starts inert: a = 0, lower bound -inf, its node's slack coefficient kept."""
        if 'table' not in self.rows:
            return
        R = self.rows['table']
        self.A[R, self.iU] = 0.0
        self.A[R, self.is_table:self.is_table + len(self.nodes)] = np.kron(
            np.eye(len(self.nodes)), np.ones((self.n_table, 1)))
        self.l[R], self.u[R] = -np.inf, np.inf

    def _reset_speed_rows(self) -> None:
        """Every speed row starts inert: c = 0, bounds ±inf, its node's slack coefficient kept."""
        if 'speed' not in self.rows:
            return
        R = self.rows['speed']
        self.A[R, self.iU] = 0.0
        self.A[R, self.is_speed:self.is_speed + len(self.nodes)] = -np.kron(
            np.eye(len(self.nodes)), np.ones((self.n_speed, 1)))
        self.l[R], self.u[R] = -np.inf, np.inf

    def set_speed_rows(self, k: int, c, branch: int = 0) -> None:
        """Up to speed_points speed rows of step k (k = 1..N) of a branch.

        c (m, 7): v̂_pᵀ J_p(q̄_k) of each point p, v̂_p its direction of travel in the previous plan.
        Point p holds c_p·q̇_k ≤ speed_max + w, with w the slack of the node (k, branch), shared by its
        points, and q̇_k = qd_free,k + V_k U:
            A[row, U] = c_p V_k,   A[row, w] = −1,   l[row] = −inf,   u[row] = speed_max − c_p·qd_free,k
        divided by ‖c_p V_k‖ like the other rows. A common step (k ≤ branch_step) has one node.
        """
        if not self.n_speed:
            raise ValueError('no speed rows: speed_points is 0')
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        c = np.atleast_2d(np.asarray(c, dtype=np.float64))
        if c.shape[0] > self.n_speed:
            raise ValueError(f'at most {self.n_speed} speed points per step, got {c.shape[0]}')
        node = self.node_index[(k, branch if k > self.branch_step else 0)]
        cols = self.inputs[self.nodes[node][1], :k].ravel()
        for j, c_j in enumerate(c):
            row = self.rows['speed'].start + self.n_speed * node + j
            row_u = c_j @ self.V[k - 1][:, :self.n_joints * k]
            norm = float(np.linalg.norm(row_u))
            scale = 1.0 / norm if norm > 1e-12 else 1.0
            self.A[row, self.iU] = 0.0
            self.A[row, cols] = scale * row_u
            self.A[row, self.is_speed + node] = -scale
            self.l[row] = -np.inf
            self.u[row] = scale * (self.cfg.speed_max - c_j @ self.qd_free[k - 1])
            self.du[row] = -scale * c_j @ self._Dqd

    def _reset_sc_rows(self) -> None:
        """Every self-collision row starts inert: a = 0, lower bound -inf, its node's slack coefficient kept."""
        if 'sc' not in self.rows:
            return
        R = self.rows['sc']
        self.A[R, self.iU] = 0.0
        self.A[R, self.is_sc:self.is_sc + len(self.nodes)] = np.kron(np.eye(len(self.nodes)), np.ones((self.n_sc, 1)))
        self.l[R], self.u[R] = -np.inf, np.inf

    def set_sc_rows(self, k: int, a, gap, q_bar_k, branch: int = 0) -> None:
        """Up to sc_rows self-collision rows of step k (k = 1..N) of a branch, linearised around q̄_k.

        a (m, 7): n̂ᵀ(J_a − J_b) of each capsule pair at q̄_k (n̂ from b to a), gap (m,): its surface gap there.
        Pair j holds ḡ_j + a_j·(q_k − q̄_k) + c ≥ sc_margin, c the slack of the node (k, branch):
            A[row, U] = a_j G_k,   A[row, c] = 1,   l[row] = sc_margin − ḡ_j + a_j·(q̄_k − q_free,k)
        divided by ‖a_j G_k‖ like the other rows.
        """
        if not self.n_sc:
            raise ValueError('no self-collision rows: sc_rows is 0')
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        a = np.atleast_2d(np.asarray(a, dtype=np.float64))
        if a.shape[0] > self.n_sc:
            raise ValueError(f'at most {self.n_sc} self-collision pairs per step, got {a.shape[0]}')
        node = self.node_index[(k, branch if k > self.branch_step else 0)]
        cols = self.inputs[self.nodes[node][1], :k].ravel()
        offset = self._joint_vector(q_bar_k, 'q_bar_k') - self.q_free[k - 1]
        G = self.G[k - 1][:, :self.n_joints * k]
        for j, (a_j, g_j) in enumerate(zip(a, np.ravel(gap))):
            row = self.rows['sc'].start + self.n_sc * node + j
            row_u = a_j @ G
            norm = float(np.linalg.norm(row_u))
            scale = 1.0 / norm if norm > 1e-12 else 1.0
            self.A[row, self.iU] = 0.0
            self.A[row, cols] = scale * row_u
            self.A[row, self.is_sc + node] = scale
            self.l[row] = scale * (self.cfg.sc_margin - g_j + a_j @ offset)
            self.u[row] = np.inf
            self.dl[row] = -scale * a_j @ self._Dq[k - 1]

    def _reset_sing_rows(self) -> None:
        """Every singularity row starts inert: g = 0, lower bound -inf, its node's slack coefficient kept."""
        self.sing_in_use = 0
        if 'sing' not in self.rows:
            return
        R = self.rows['sing']
        self.A[R, self.iU] = 0.0
        self.A[R, self.is_sing:self.is_sing + len(self.nodes)] = np.kron(np.eye(len(self.nodes)),
                                                                          np.ones((self.n_sing, 1)))
        self.l[R], self.u[R] = -np.inf, np.inf

    def set_sing_row(self, k: int, j: int, grad, value, floor, q_bar_k, branch: int = 0) -> None:
        """Singularity row j (0 shoulder, 1 wrist) of step k (k = 1..N) of a branch, linearised around q̄_k.

        grad (7,): ∇m at q̄_k, value: m there, floor: its bound. With c the slack of the node (k, branch):
            m̄ + g·(q_k − q̄_k) + c ≥ floor
            A[row, U] = g G_k,   A[row, c] = 1,   l[row] = floor − m̄ + g·(q̄_k − q_free,k)
        divided by ‖g G_k‖ like the other rows.
        """
        if not self.n_sing:
            raise ValueError('no singularity rows: sing_rows is off')
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        if not 0 <= j < self.n_sing:
            raise IndexError(f'row j must be in 0..{self.n_sing - 1}, got {j}')
        g = self._joint_vector(grad, 'grad')
        node = self.node_index[(k, branch if k > self.branch_step else 0)]
        cols = self.inputs[self.nodes[node][1], :k].ravel()
        offset = self._joint_vector(q_bar_k, 'q_bar_k') - self.q_free[k - 1]
        row = self.rows['sing'].start + self.n_sing * node + j
        row_u = g @ self.G[k - 1][:, :self.n_joints * k]
        norm = float(np.linalg.norm(row_u))
        scale = 1.0 / norm if norm > 1e-12 else 1.0
        self.A[row, self.iU] = 0.0
        self.A[row, cols] = scale * row_u
        self.A[row, self.is_sing + node] = scale
        self.l[row] = scale * (float(floor) - float(value) + g @ offset)
        self.u[row] = np.inf
        self.dl[row] = -scale * g @ self._Dq[k - 1]
        self.sing_in_use += 1

    def _set_slew_rows(self, tick: Optional[float] = None) -> None:
        """The slew rows of this cycle, on u_0 (common to every branch) and its joint's slack e:
            u_0 − e ≤ u_prev + slew_max·dt     (upper row: A = [1, −1], l = −inf)
            u_0 + e ≥ u_prev − slew_max·dt     (lower row: A = [1, +1], u = +inf)"""
        if not self.n_slew:
            return
        R, n, step = self.rows['slew'], self.n_joints, self.cfg.slew_max * (self.dt if tick is None else tick)
        cols = self.inputs[0, 0]
        for joint in range(n):
            up, lo = R.start + joint, R.start + n + joint
            self.A[up, cols[joint]] = self.A[lo, cols[joint]] = 1.0
            self.A[up, self.is_slew + joint], self.A[lo, self.is_slew + joint] = -1.0, 1.0
            self.l[up], self.u[up] = -np.inf, self.u_prev[joint] + step
            self.l[lo], self.u[lo] = self.u_prev[joint] - step, np.inf

    def _reset_shield_rows(self) -> None:
        """Every shield row starts inert (no u_0 coefficient, lower bound −inf)."""
        if 'shield' not in self.rows:
            return
        R = self.rows['shield']
        self.A[R, :] = 0.0
        self.l[R], self.u[R] = -np.inf, np.inf
        self.dl[R] = 0.0
        self.shield_in_use = 0

    def set_shield_rows(self, A, h_base, gain, group) -> int:
        """The CBF's rows on u_0 (utils/shield_rows.py), the first shield_rows of them; returns how many were set.

            âᵀu_0 + s_group ≥ −(h_base + γ·aᵀq̇_0)/‖a‖,   â = a/‖a‖ (rows in m/s², as the human rows in m)

        The bound is affine in q̇_0, so the fast re-solves (refresh) move it with their state, as every other row.
        Callable after begin_cycle (a build) and between fast re-solves: then the snapshot refresh() starts from is
        updated too, and the DAQP workspace (built on the old A) is dropped. Rows past the count stay inert."""
        if 'shield' not in self.rows:
            return 0
        self._reset_shield_rows()
        A = np.asarray(A, dtype=np.float64).reshape(-1, self.n_joints)
        h_base = np.ravel(np.asarray(h_base, dtype=np.float64))
        gain = np.ravel(np.asarray(gain, dtype=np.float64))
        group = np.ravel(np.asarray(group)).astype(int)
        R = self.rows['shield']
        cols = self.inputs[0, 0]
        qd_ref = self.x_ref[self.n_joints:2 * self.n_joints]     # the q̇_0 the stored bounds are evaluated at
        snap_l = self._snapshot[1] if self._snapshot is not None else None
        set_rows = 0
        for i in range(A.shape[0]):
            if set_rows == self.n_shield:
                break
            norm = float(np.linalg.norm(A[i]))
            if norm < 1e-9 or not 0 <= group[i] < self.n_shield_slack:
                continue
            row = R.start + set_rows
            self.A[row, cols] = A[i] / norm
            self.A[row, self.is_shield + group[i]] = 1.0
            lower = -(h_base[i] + gain[i] * float(A[i] @ qd_ref)) / norm
            self.l[row], self.u[row] = lower, np.inf
            self.dl[row] = -(gain[i] / norm) * (A[i] @ self._Dqd)
            if snap_l is not None:
                snap_l[row] = lower
            set_rows += 1
        if snap_l is not None:
            snap_l[R.start + set_rows:R.stop] = -np.inf
            self._daqp_model, self._daqp_sense = None, None
        self.shield_in_use = set_rows
        return set_rows

    def shield_violation(self, U) -> float:
        """[m/s²] how far u_0 of U falls short of the shield rows in use (0 = all kept; > 0 = their slack)."""
        if 'shield' not in self.rows or not self.shield_in_use:
            return 0.0
        R = self.rows['shield']
        rows = slice(R.start, R.start + self.shield_in_use)
        u0 = np.asarray(U, dtype=np.float64)[self.inputs[0, 0]]
        return float(max(0.0, np.max(self.l[rows] - self.A[rows][:, self.inputs[0, 0]] @ u0)))

    def _reset_workspace_rows(self) -> None:
        """Every workspace row starts inert: c = 0, lower bound -inf, its node's slack coefficient kept."""
        if 'ws' not in self.rows:
            return
        R = self.rows['ws']
        self.A[R, self.iU] = 0.0
        self.A[R, self.is_ws:self.is_ws + len(self.nodes)] = np.kron(np.eye(len(self.nodes)), np.ones((self.n_ws, 1)))
        self.l[R], self.u[R] = -np.inf, np.inf

    def set_workspace_rows(self, k: int, positions, jacobians, q_bar_k, branch: int = 0) -> None:
        """The workspace rows of step k (k = 1..N) of a branch, on up to workspace_points tool points.

        positions (m, 3), jacobians (m, 3, 6): each point and its position Jacobian at q̄_k. With the point
        linearised, p_k = p̄ + J(q_k − q̄_k), each face is c·q_k ≥ b on the node's slack o:
            floor     c =  J_z            b =  z_min − z̄ + J_z q̄_k
            ceiling   c = −J_z            b = −z_max + z̄ − J_z q̄_k
            reach     c = −g, g = (x̄J_x + ȳJ_y)/r̄,   b = −reach_max + r̄ − g q̄_k
        and with q_k = q_free,k + G_k U:  A[row, U] = c G_k,  A[row, o] = 1,  l[row] = b − c·q_free,k,
        divided by ‖c G_k‖ like the other rows.
        """
        if not self.n_ws:
            raise ValueError('no workspace rows: workspace_rows is off')
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        positions = np.atleast_2d(np.asarray(positions, dtype=np.float64))
        jacobians = np.asarray(jacobians, dtype=np.float64).reshape(-1, 3, self.n_joints)
        if positions.shape[0] > self.n_ws // 3:
            raise ValueError(f'at most {self.n_ws // 3} workspace points, got {positions.shape[0]}')
        cfg = self.cfg
        node = self.node_index[(k, branch if k > self.branch_step else 0)]
        cols = self.inputs[self.nodes[node][1], :k].ravel()
        q_bar_k = self._joint_vector(q_bar_k, 'q_bar_k')
        G = self.G[k - 1][:, :self.n_joints * k]
        for j, (p, J) in enumerate(zip(positions, jacobians)):
            r_bar = float(np.hypot(p[0], p[1]))
            g = (p[0] * J[0] + p[1] * J[1]) / max(r_bar, 1e-6)
            faces = ((J[2], cfg.workspace_z_min - p[2] + J[2] @ q_bar_k),
                     (-J[2], -cfg.workspace_z_max + p[2] - J[2] @ q_bar_k),
                     (-g, -cfg.workspace_reach_max + r_bar - g @ q_bar_k))
            for f, (c, b) in enumerate(faces):
                row = self.rows['ws'].start + self.n_ws * node + 3 * j + f
                row_u = c @ G
                norm = float(np.linalg.norm(row_u))
                scale = 1.0 / norm if norm > 1e-12 else 1.0
                self.A[row, self.iU] = 0.0
                self.A[row, cols] = scale * row_u
                self.A[row, self.is_ws + node] = scale
                self.l[row] = scale * (b - c @ self.q_free[k - 1])
                self.u[row] = np.inf
                self.dl[row] = -scale * c @ self._Dq[k - 1]

    def set_table_rows(self, k: int, jz, z_bar, radii, q_bar_k, branch: int = 0) -> None:
        """Up to table_points table rows of step k (k = 1..N) of a branch, linearised around q̄_k.

        jz      (m, 7)  z row of the position Jacobian of each control point at q̄_k
        z_bar   (m,)    its height at q̄_k
        radii   (m,)    its radius
        q_bar_k (7,)    linearisation point (the shifted plan)
        Point j holds z̄_j + jz_j·(q_k − q̄_k) + t ≥ table_height + table_margin + r_j, with t the
        slack of the node (k, branch), shared by its points:
            A[row, U] = jz_j G_k,   A[row, t] = 1
            l[row]    = table_height + table_margin + r_j − z̄_j + jz_j·(q̄_k − q_free,k),   u[row] = +inf
        divided by ‖jz_j G_k‖ like a human row. A common step (k ≤ branch_step) has one node.
        """
        if not self.n_table:
            raise ValueError('no table rows: table_points is 0')
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        jz = np.atleast_2d(np.asarray(jz, dtype=np.float64))
        if jz.shape[0] > self.n_table:
            raise ValueError(f'at most {self.n_table} table points per step, got {jz.shape[0]}')
        node = self.node_index[(k, branch if k > self.branch_step else 0)]
        cfg, cols = self.cfg, self.inputs[self.nodes[node][1], :k].ravel()
        offset = self._joint_vector(q_bar_k, 'q_bar_k') - self.q_free[k - 1]
        for j, (jz_j, z_j, r_j) in enumerate(zip(jz, np.ravel(z_bar), np.ravel(radii))):
            row = self.rows['table'].start + self.n_table * node + j
            row_u = jz_j @ self.G[k - 1][:, :self.n_joints * k]
            norm = float(np.linalg.norm(row_u))
            scale = 1.0 / norm if norm > 1e-12 else 1.0
            self.A[row, self.iU] = 0.0
            self.A[row, cols] = scale * row_u
            self.A[row, self.is_table + node] = scale
            self.l[row] = scale * (cfg.table_height + cfg.table_margin + r_j - z_j + jz_j @ offset)
            self.u[row] = np.inf
            self.dl[row] = -scale * jz_j @ self._Dq[k - 1]

    def _human_index(self, k: int, branch: int) -> int:
        """Index, in a human row block and among the slacks, of the first pair of step k of a branch."""
        return (branch * self.n_steps + k - 1) * self.n_pairs

    def set_fresh_offsets(self, index, delta_d) -> None:
        """The distance of human rows `index` (their index in the human block, as _human_index + pair) is now
        d̄ + delta_d (a newer measurement of the obstacle, 3/12/2026): their lower bounds (both human blocks) move by
        −scale·delta_d on the next refresh(). Replaces the previous offsets; empty index = none."""
        self.l_fresh[:] = 0.0
        index = np.asarray(index, dtype=int)
        if not index.size:
            return
        delta_d = np.asarray(delta_d, dtype=np.float64)
        for b, block in enumerate(self.human_blocks):
            self.l_fresh[self.rows[block].start + index] = -self._human_scale[b, index] * delta_d

    def set_human_rows(self, k: int, a, d_bar, margin, q_bar_k, branch: int = 0, push=None, d_rate=None) -> None:
        """Up to K distance rows of step k (k = 1..N) of a branch, linearised around q̄_k.

        a       (m, 7)  n̂ᵀ J_c(q̄_k) of each robot-point / human-capsule pair
        d_bar   (m,)    distance at q̄_k from the human capsule predicted at τ_k
        margin  (m,)    m(τ_k) of each pair (prediction uncertainty)
        q_bar_k (7,)    linearisation point (the shifted plan)
        push    (m,)    bool, optional: True = push on push_band (people, known spheres; default all), False = a depth
                        point (push_band_depth, w_push_depth, w_depth_damping: its distance carries the blind halo)
        d_rate  (m,)    optional ∂d̄/∂t from the obstacle's own motion (−n̂ᵀv of a moving sphere / depth point, 0 for
                        the arms): the fast re-solve moves d̄ by d_rate·Δt (refresh t_shift)
        with m ≤ K; the caller keeps the K pairs with the smallest d_bar.

        Pair j holds d_k ≥ d_safe + δ + m_j ('human' block) and, with T = human_lookahead_s > 0,
        d_k + T·ḣ_k ≥ d_safe + δ + m_j ('lookahead' block), d_k = d̄_j + a_j·(q_k − q̄_k) and ḣ_k = a_j·q̇_k (the robot's
        own approach speed; the human's motion is in d̄_j). Both rows have index (i·N + k-1)·K + j in their block
        (branch i) and share the slack s_jk (t = 0 in 'human', T in 'lookahead'):
            A[row, U] = a_j (G_k + t V_k),   A[row, s_jk] = 1
            l[row]    = d_safe + δ + m_j - d̄_j + a_j·(q̄_k - q_free,k) - t a_j·qd_free,k,   u[row] = +inf
        Each row is divided by ‖a_j (G_k + t V_k)‖ (same constraint, slack still in metres): unscaled, the dt²-sized U
        entries next to the slack's 1 stalled the solver.
        """
        if not 1 <= k <= self.n_steps:
            raise IndexError(f'step k must be in 1..{self.n_steps}, got {k}')
        a = np.atleast_2d(np.asarray(a, dtype=np.float64))
        if a.shape[0] > self.n_pairs:
            raise ValueError(f'at most {self.n_pairs} pairs per step, got {a.shape[0]}')
        cfg, first = self.cfg, self._human_index(k, branch)
        cols = self.inputs[branch, :k].ravel()
        q_bar_k = self._joint_vector(q_bar_k, 'q_bar_k')
        offset = q_bar_k - self.q_free[k - 1]
        rate = np.zeros(a.shape[0]) if d_rate is None else np.ravel(np.asarray(d_rate, dtype=np.float64))
        if not np.ravel(d_bar).size:
            return            # no pair this step
        relax = np.zeros(a.shape[0])
        if cfg.human_recover_accel > 0.0 or cfg.depth_recover_accel > 0.0:
            # violation of each row if the arm stayed at q_0, allowed to shrink by what the arm can win back
            h0 = np.ravel(d_bar) + a @ (self.q0 - q_bar_k) - (cfg.d_safe + cfg.delta + np.ravel(margin))
            is_depth = np.zeros(a.shape[0], bool) if push is None else ~np.asarray(push, bool)
            accel = np.where(is_depth, cfg.depth_recover_accel, cfg.human_recover_accel)
            back = np.where(accel > 0.0, 0.5 * accel * (k * self.dt) ** 2, np.inf)
            relax = np.minimum(np.minimum(h0, 0.0) + back, 0.0)
        m = a.shape[0]
        d_rows, m_rows = np.ravel(d_bar) - relax, np.ravel(margin)
        a_off, a_Dq = a @ offset, a @ self._Dq[k - 1]
        span = _as_slice(cols)
        slack_cols = self.nu + first + np.arange(m)
        for b, block in enumerate(self.human_blocks):
            t = cfg.human_lookahead_s if block == 'lookahead' else 0.0
            # every pair of the step at once (vectorised 2/12/2026: the same rows as the former per-pair loop)
            rows = self.rows[block].start + first + np.arange(m)
            row_u = a @ (self.G[k - 1] + t * self.V[k - 1])[:, :self.n_joints * k]
            norm = np.linalg.norm(row_u, axis=1)
            scale = np.where(norm > 1e-12, 1.0 / np.maximum(norm, 1e-300), 1.0)
            if isinstance(span, slice):
                self.A[rows, span] = scale[:, None] * row_u
            else:
                self.A[np.ix_(rows, cols)] = scale[:, None] * row_u
            self.A[rows, slack_cols] = scale
            self.l[rows] = scale * (cfg.d_safe + cfg.delta + m_rows - d_rows + a_off
                                    - (t * (a @ self.qd_free[k - 1]) if t else 0.0))
            self.u[rows] = np.inf
            self.dl[rows] = -scale[:, None] * (a_Dq + (t * (a @ self._Dqd) if t else 0.0))
            self.dl_t[rows] = -scale * rate
            self._human_scale[b, first:first + m] = scale
        known = np.ones(a.shape[0], dtype=bool) if push is None else np.asarray(push, dtype=bool)
        d_bar, margin = np.ravel(d_bar), np.ravel(margin)
        if cfg.w_push > 0.0 and cfg.push_band > 0.0 and known.any():
            self._add_push_terms(k, a[known], d_bar[known], margin[known], offset, branch, cfg.push_band, cfg.w_push,
                                 rate[known], speed_band=cfg.push_speed_s > 0.0)
        depth = ~known
        if cfg.push_band_depth > 0.0 and depth.any():
            if cfg.w_push_depth > 0.0:
                self._add_push_terms(k, a[depth], d_bar[depth], margin[depth], offset, branch,
                                     cfg.push_band_depth, cfg.w_push_depth, rate[depth])
            if cfg.w_depth_damping > 0.0:
                self._add_damping_terms(k, a[depth], d_bar[depth], margin[depth], branch)

    def _add_damping_terms(self, k: int, a, d_bar, margin, branch: int) -> None:
        """Damping of the depth pairs of step k inside push_band_depth: w_depth_damping·ρ_j·ḣ_k², with
        ḣ_k = a_j·q̇_k = a_j·(qd_free,k + V_k U) and ρ_j = (b_j − d̄_j)/push_band_depth in [0, 1],
        b_j = d_safe + δ + m_j + push_band_depth: no cost at the band's edge, full at the row. ḣ = 0 at rest,
        so it shifts no equilibrium (the distance push does, by ~45 % of its band)."""
        cfg = self.cfg
        weight = cfg.w_depth_damping * (self.weights[branch] if self.n_branches > 1 else 1.0)
        cols = self.inputs[branch, :k].ravel()
        V = self.V[k - 1][:, :self.n_joints * k]
        for a_j, d_j, m_j in zip(a, d_bar, margin):
            rho = (cfg.d_safe + cfg.delta + m_j + cfg.push_band_depth - d_j) / cfg.push_band_depth
            if rho <= 0.0:
                continue
            self._add_quadratic(np.atleast_2d(a_j @ V), np.array([-a_j @ self.qd_free[k - 1]]),
                                weight * min(rho, 1.0), cols, self._stage_terms if k == 1 else None,
                                dc=-np.atleast_2d(a_j @ self._Dqd))

    def _add_push_terms(self, k: int, a, d_bar, margin, offset, branch: int, push_band: float,
                        w_push: float, d_rate=None, speed_band: bool = False) -> None:
        """The early push of the pairs of step k inside the band: for pair j with d̄_j < b_j,
            b_j = d_safe + δ + m_j + push_band   (push_band, or push_band_depth for depth points),
        + min(push_speed_s·(−d_rate_j)⁺, push_speed_band_max) with speed_band (people and known spheres),
        add w_push·π_i·(b_j − d_k)² with d_k = d̄_j + a_j·(q_k − q̄_k) and q_k = q_free,k + G_k U:
            ‖a_j G_k U − c_j‖²,   c_j = b_j − d̄_j + a_j·(q̄_k − q_free,k)
        Gauss-Newton around q̄_k, as the tracking terms. A pair outside the band adds nothing, and at its
        edge the residual is zero, so the cost does not jump as a pair enters or leaves it. Each branch
        writes its rows at every step, so its terms weigh π_i (they add up to one term per step)."""
        cfg = self.cfg
        weight = w_push * (self.weights[branch] if self.n_branches > 1 else 1.0)
        cols = self.inputs[branch, :k].ravel()
        G = self.G[k - 1][:, :self.n_joints * k]
        rates = np.zeros(len(a)) if d_rate is None else np.ravel(d_rate)
        for a_j, d_j, m_j, r_j in zip(a, np.ravel(d_bar), np.ravel(margin), rates):
            band = cfg.d_safe + cfg.delta + m_j + push_band
            if speed_band:
                band += min(cfg.push_speed_s * max(-r_j, 0.0), cfg.push_speed_band_max)
            if d_j >= band:
                continue
            self._add_quadratic(np.atleast_2d(a_j @ G), np.array([band - d_j + a_j @ offset]), weight, cols,
                                self._stage_terms if k == 1 else None, dc=-np.atleast_2d(a_j @ self._Dq[k - 1]),
                                dct=np.array([-r_j]))

    # ── Solve ───────────────────────────────────────────────────────────────

    def __getstate__(self):
        """Copies and pickles (the fast ticks' copy, the build process) leave the DAQP workspace behind."""
        state = self.__dict__.copy()
        state['_daqp_model'], state['_daqp_sense'] = None, None
        return state

    # Members fixed at construction (horizon, discretisation, sparsity patterns) and the build's own cache
    _STATIC = ('G', 'V', '_Dq', '_Dqd', '_Du', '_A_pattern', '_reg_cache')

    def transfer_state(self) -> dict:
        """What a build hands to the fast ticks in another process (2/12/2026): the cycle's arrays without the static
        members (the receiver's own problem, from the same settings, has them) and A as its values on the fixed
        sparsity pattern. The whole pickled problem was ~1.6 MB per build (A dense 0.76 MB, the patterns 0.33 MB);
        this is about half. A with an entry off the pattern (not expected) travels dense."""
        state = self.__getstate__()
        for name in self._STATIC:
            state.pop(name, None)
        values = csc_values(self._A_pattern, self.A)
        if np.count_nonzero(self.A) == np.count_nonzero(values):
            state['A'] = None
            state['_A_values'] = values
        return state

    def from_transfer(self, state: dict) -> 'MPCProblem':
        """A problem from transfer_state() of a build of the same settings: this one's static members (shared, read
        only on the fast ticks), the build's arrays."""
        new = copy.copy(self)
        new.__dict__.update(state)
        values = new.__dict__.pop('_A_values', None)
        if values is not None:
            _, rows, cols = self._A_pattern
            new.A = np.zeros_like(self.A)
            new.A[rows, cols] = values
        return new

    def refresh(self, q0, qd0, u_prev, targets=None, tick: Optional[float] = None, t_shift: float = 0.0) -> None:
        """The QP of this cycle at a new state, its linearisation kept (the fast re-solve, as the CBF's QP tick
        between two geometry rebuilds): H and A as built, and with x = (q_0, q̇_0, u_prev)
            g = g_built + ∂g/∂x·(x − x_built) + Σ_k ∂g/∂target_k·(target_k − target_k,built)
            l, u likewise (finite bounds), and the slew rows at the tick's size, slew_max·tick.
        Exact for every term and row of the build: they are affine in x and in the targets. The limit rows' bounds
        are set again at this state (_limit_bounds). Kept as built: the linearisation (Jacobians, distances, q̄_k) and the weights.
        targets (N, 3): the TCP target of each step; None = as built. t_shift [s]: how much later than the build's the
        nodes now are: the rows (and pushes) of moving obstacles move by their d_rate·t_shift (set_human_rows)."""
        if self._snapshot is None:
            self._snapshot = (self.g.copy(), self.l.copy(), self.u.copy())
        g, l, u = self._snapshot
        self.q0 = self._joint_vector(q0, 'q0')
        self.qd0 = self._joint_vector(qd0, 'qd0')
        self.u_prev = self._joint_vector(u_prev, 'u_prev')
        self.q_free, self.qd_free = self.free_response(self.q0, self.qd0)
        dx = np.concatenate((self.q0, self.qd0, self.u_prev)) - self.x_ref
        self.g = g + self.dg @ dx + self.g_t * t_shift
        if targets is not None:
            dt_ = np.asarray(targets, dtype=np.float64).reshape(self.n_steps, 3) - self.target_ref
            self.g += np.tensordot(self.dg_target, dt_, axes=([1, 2], [0, 1]))
        with np.errstate(invalid='ignore'):          # ±inf + 0 stays ±inf
            self.l = np.where(np.isfinite(l), l + self.dl @ dx + self.dl_t * t_shift + self.l_fresh, l)
            self.u = np.where(np.isfinite(u), u + self.du @ dx, u)
        self._limit_bounds()          # exact at this state, its braking included (not the build's)
        self._set_slew_rows(tick)
        self.fast = True

    def solve(self, U_bar) -> Optional[np.ndarray]:
        """Solve the QP of this cycle; U (7N,) or None if it was not solved.

        U_bar is the shifted previous plan: the centre of the trust region and of the row screening.
        """
        U_bar = np.asarray(U_bar, dtype=np.float64).ravel()
        R = self.rows['u']
        bound = np.tile(self.qddot_max, self.nu // self.n_joints)
        lo, hi = -bound, bound
        if self.cfg.trust_region > 0.0:
            lo = np.maximum(lo, U_bar - self.cfg.trust_region)
            hi = np.minimum(hi, U_bar + self.cfg.trust_region)
            # The braking the limit rows count on always stays inside the box
            brake = np.empty(self.nu)
            for i in range(self.n_branches):
                brake[self.inputs[i].ravel()] = self.u_brake.ravel()
            lo, hi = np.minimum(lo, brake), np.maximum(hi, brake)
        if self.u0_box is not None:
            # The shield's slew box on u_0 (shield-aware MPC): as hard as it is in the CBF; an empty
            # intersection keeps the edge of the slew box nearest the box
            c = self.inputs[0, 0]
            b_lo, b_hi = (np.asarray(v, dtype=np.float64) for v in self.u0_box)
            lo_c, hi_c = np.maximum(lo[c], b_lo), np.minimum(hi[c], b_hi)
            bad = lo_c > hi_c
            lo_c[bad] = hi_c[bad] = np.clip(np.where(b_lo[bad] > hi[c][bad], b_lo[bad], b_hi[bad]), lo[c][bad], hi[c][bad])
            lo[c], hi[c] = lo_c, hi_c
        self.l[R], self.u[R] = lo, hi

        x, duals, status, solved, iterations, solve_time = self._solve_daqp(U_bar)
        if not solved and status == 'primal infeasible' and self.u0_box is not None:
            # The shield's slew box can leave out the braking the limit rows were relaxed to (braking_profile): the
            # CBF dodging near a joint limit or fast, the MPC must brake harder than the CBF's slew allows. Solved
            # again with that braking inside the box, as the trust region keeps it (9/12/2026, MPC+CBF robot run
            # 13:01: 370 builds of 3263 primal infeasible, j1 within 3° of its limit at 28 % of them, 19 brakes)
            c = self.inputs[0, 0]
            lo[c], hi[c] = np.minimum(lo[c], self.u_brake[0]), np.maximum(hi[c], self.u_brake[0])
            self.l[R], self.u[R] = lo, hi
            x, duals, status, solved, it2, t2 = self._solve_daqp(U_bar)
            iterations, solve_time = iterations + it2, solve_time + t2
        solved = solved and x is not None and bool(np.all(np.isfinite(x)))
        self.diag = self._diagnose(x, duals, status, solved, iterations, solve_time)
        if solved:
            self.diag.input_step = float(np.abs(x[:self.n_joints] - self.u_prev).max())
            change = np.abs(x[:self.nu] - U_bar)
            self.diag.plan_change = float(change.max())
            lead = self.inputs[self.most_probable_branch]
            self.diag.plan_change_lead = float(change[lead.ravel()].max())
            head = min(max(int(self.cfg.branch_step), 1), self.n_steps)
            self.diag.plan_change_head = float(change[lead[:head].ravel()].max())
        return x[:self.nu].copy() if solved else None

    def _solve_daqp(self, U_bar):
        """Dense active set on the same H, g, A, l, u (rows with l = u as equalities); the first rows, 'u' and 's', are
        the identity on z and go to DAQP as simple bounds. Fast re-solves with fast_hot_start: one daqp.Model per build,
        updated with g and the bounds, warm from the previous tick's active set (set up again if the equality pattern
        changes).

        Row screening (screen_rows): DAQP's setup is dense, O(rows·vars²), and most rows are far from binding. DAQP gets
        only the rows within screen_margin of binding at the shifted plan Ū (and their slack columns); the solution is
        checked on every row left out, and a violated one joins the set for another solve. A reduced solution feasible
        for every row is the full optimum: the same answer, ~0.6 ms instead of 19."""
        lower, upper = np.maximum(self.l, -DAQP_INF), np.minimum(self.u, DAQP_INF)
        nz, nu = self.nz, self.nu
        A = self.A[nz:]
        lo, up = lower[nz:], upper[nz:]
        live = (lo > -DAQP_INF) | (up < DAQP_INF)             # a row with no finite side never binds
        hot = self.fast and self.cfg.fast_hot_start
        if not self.cfg.screen_rows:
            keep = np.ones(len(lo), dtype=bool)
        elif hot and self._daqp_model is not None:
            keep = self._daqp_sense[0]                        # the working set of this build's workspace
        else:
            z0 = np.concatenate((np.asarray(U_bar, dtype=np.float64), np.zeros(self.ns)))
            Az = A @ z0
            with np.errstate(invalid='ignore'):
                slack = np.minimum(np.where(lo > -DAQP_INF, Az - lo, np.inf), np.where(up < DAQP_INF, up - Az, np.inf))
            keep = live & ((slack < self.cfg.screen_margin * np.linalg.norm(A[:, :nu], axis=1)) | (lo == up))
        iterations, solve_time = 0, 0.0
        # Warm start (9/12/2026): every QP DAQP sets up (a screening round, a fast workspace set up again with rows the
        # last one left out) starts from the latest multipliers instead of from nothing: this solve's previous round,
        # else the last fast tick's, else the build's. The optimum is the same; on the QPs of a person on the robot
        # (test_hard, 3 branches) a build 27 -> 20 ms, a fast tick set up again 26 -> 14 ms (p50)
        lam_prev = None
        budget = 1e-3 * (self.cfg.fast_time_limit_ms if self.fast else self.cfg.build_time_limit_ms * self.build_time_scale)
        flag, xr = 0, None
        for _ in range(SCREEN_ROUNDS):
            limit = budget - solve_time if budget > 0.0 else 0.0
            if budget > 0.0 and limit <= 0.0:
                flag, xr = -7, None                           # DAQP's 'time limit reached'
                break
            cols = np.ones(nz, dtype=bool)
            cols[nu:] = np.any(A[keep][:, nu:] != 0.0, axis=0)
            ci, ri = np.flatnonzero(cols), np.flatnonzero(keep)
            lo_k, up_k = np.concatenate((lower[:nz][ci], lo[ri])), np.concatenate((upper[:nz][ci], up[ri]))
            sense = np.where(lo_k == up_k, DAQP_EQUALITY, 0).astype(np.int32)
            g = self.g[ci]
            if hot:
                key = self._daqp_sense
                if (self._daqp_model is None or not np.array_equal(keep, key[0]) or not np.array_equal(sense, key[2])):
                    self._daqp_model = daqp.Model()
                    start = next((lam for lam in (lam_prev, self._hot_lam, self._build_lam)
                                  if lam is not None and len(lam) == len(lower)), None)
                    dual = {} if start is None else {'dual_start': np.concatenate((start[ci], start[nz + ri]))}
                    self._daqp_model.setup(self.H[np.ix_(ci, ci)], g, A[np.ix_(ri, ci)], up_k, lo_k, sense, **dual)
                    self._daqp_sense = (keep, cols, sense)
                else:
                    self._daqp_model.update(f=g, bupper=up_k, blower=lo_k)
                self._daqp_model.settings = {'time_limit': limit}
                xr, _, flag, info = self._daqp_model.solve()
            else:
                # A build: same row layout every cycle, so the last build's multipliers are a good first active set
                # (DAQP only uses them as the starting guess; the optimum is the same)
                warm = {}
                start = lam_prev if lam_prev is not None else self._build_lam
                if self.cfg.fast_hot_start and start is not None and len(start) == len(lower):
                    warm['dual_start'] = np.concatenate((start[ci], start[nz + ri]))
                xr, _, flag, info = daqp.solve(self.H[np.ix_(ci, ci)], g, A[np.ix_(ri, ci)], up_k, lo_k, sense,
                                               time_limit=limit, **warm)
            iterations += int(info['iterations'])
            solve_time += float(info['solve_time'])
            if flag not in (1, 2) or xr is None:
                break
            x = np.zeros(nz)
            x[ci] = xr
            lam_prev = np.zeros(len(lower))
            lam_r = np.asarray(info['lam'], dtype=np.float64)
            lam_prev[ci], lam_prev[nz + ri] = lam_r[:len(ci)], lam_r[len(ci):]
            Ax = A @ x
            tol = SCREEN_TOL * (1.0 + np.abs(np.where(Ax < lo, lo, up)))
            out = live & ~keep & ((Ax < lo - tol) | (Ax > up + tol))
            if not out.any():
                break
            keep = keep | out
        lam = None
        if flag in (1, 2) and xr is not None:
            lam = lam_prev
            if hot:
                self._hot_lam = lam.copy()
            else:
                self._build_lam = lam.copy()
        else:
            x = xr
        return (x, lam, DAQP_STATUS.get(flag, f'exitflag {flag}'), flag in (1, 2), iterations, solve_time)

    def _diagnose(self, x, duals, status: str, solved: bool, iterations: int,
                  solve_time: float) -> MPCDiagnostics:
        """duals: one multiplier per row of A (sign: + at the upper bound, − at the lower)."""
        diag = MPCDiagnostics(status=status, solved=solved, iterations=iterations,
                              solve_time_ms=1e3 * solve_time)
        if not solved:
            return diag
        cfg, U, s = self.cfg, x[self.iU], x[self.iS]
        diag.cost = float(0.5 * x @ self.H @ x + self.g @ x)
        if self.fast:        # refresh() moved g but not the constant nor the kept stage terms
            diag.cost_full = diag.stage_cost = diag.terminal_cost = float('nan')
        else:
            diag.cost_full = diag.cost + self.cost_constant
            s_1 = np.concatenate([s[self._human_index(1, i):self._human_index(1, i) + self.n_pairs]
                                  for i in range(self.n_branches)])
            diag.stage_cost = (self._terms_cost(self._stage_terms, U)
                               + float(cfg.slack_linear * s_1.sum() + 0.5 * cfg.slack_quadratic * s_1 @ s_1))
            diag.terminal_cost = self._terms_cost(self._terminal_terms, U)
        if duals is not None and len(duals) == self.n_rows and np.all(np.isfinite(duals)):
            lam = np.abs(np.asarray(duals, dtype=np.float64))
            diag.lambda_accel = float(lam[self.rows['u']].max())
            diag.lambda_position = float(max(lam[self.rows['q']].max(), lam[self.rows['stop']].max()))
            diag.lambda_velocity = float(lam[self.rows['qd']].max())
            # A human row was divided by its norm (scale): its multiplier per metre is λ·scale.
            # The two rows of a pair share a slack: their multipliers add up against ρ
            diag.lambda_human = float(sum(lam[self.rows[block]] * self._human_scale[b]
                                          for b, block in enumerate(self.human_blocks)).max())
        in_use = np.isfinite(self.l[self.rows['human']])
        diag.human_rows = int(in_use.sum())
        if diag.human_rows:
            # Per pair, the tighter of its rows: (lookahead) distance minus what the row asks
            # for, without the slack's help [m]
            clearance = np.min([(self.A[self.rows[block], self.iU] @ x[self.iU] - self.l[self.rows[block]])
                                / self._human_scale[b] for b, block in enumerate(self.human_blocks)], axis=0)[in_use]
            diag.human_binding = int(np.sum(clearance <= BINDING_TOL))
            diag.human_clearance = float(clearance.min())
        safety = x[self.nu:self.is_slew] if self.n_slew else x[self.iS]
        diag.max_slack = float(max(0.0, safety.max())) if len(safety) else 0.0
        at_box = np.abs(x[self.iU]) >= np.tile(self.qddot_max, self.nu // self.n_joints) - 1e-3
        diag.accel_saturation = float(at_box.mean())
        return diag

    @staticmethod
    def _terms_cost(terms, U) -> float:
        """Σ ‖M U[cols] − c‖²_W over the (M, c, W, cols) kept by _add_quadratic."""
        total = 0.0
        for M, c, W, cols in terms:
            e = M @ U[cols] - c
            total += float(e @ (W * e if np.ndim(W) == 0 else W @ e))
        return total

    def first_input(self, U) -> np.ndarray:
        """u_0 of a solution, the input to apply now."""
        return np.asarray(U, dtype=np.float64)[:self.n_joints].copy()


# ── Fixed-pattern CSC matrices ──────────────────────────────────────────────

def csc_pattern(mask: np.ndarray):
    """(pattern, rows, cols): a CSC matrix of the mask and the (row, col) of each stored entry."""
    pattern = sparse.csc_matrix(mask.astype(np.float64))
    pattern.sort_indices()
    cols = np.repeat(np.arange(mask.shape[1]), np.diff(pattern.indptr))
    return pattern, pattern.indices.copy(), cols


def csc_values(pattern, dense: np.ndarray) -> np.ndarray:
    """The entries of a dense matrix at the pattern's positions, in CSC order."""
    _, rows, cols = pattern
    return dense[rows, cols]
