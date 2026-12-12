"""mpc_commander's control_loop around the QP: where the plan starts and from which q̈.

- The plan starts at t0 = now + input_delay_s (when u_0 reaches the controller), from the
  measured state predicted to t0 with the q̈ in force: q0 = q + τq̇ + ½τ²u, q̇0 = q̇ + τu.
- The q̈ in force is the shield's last output while it is fresh (a CBF downstream), else
  the MPC's own last u; it is also the jerk term's u_prev.
- The task preview is sampled from t0, and input_delay_s must stay below dt.
- The position weight of each step drops to transit_scale of w_position where the task moves
  (its speed: the preview's over the clock rate), and is held while the clock is stalled.
- The human rows take the keypoints from the arm's forecaster and the margin from its conformal
  margin, the sigma one until that is calibrated.

The real node on its own ROS context (domain 89), publishers replaced by sinks, its clock
driven from here: one control_loop per test, nothing reaches another graph.
"""

import numpy as np
import pytest
import rclpy
from rclpy.clock import ClockType
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from franka_msgs.msg import HumanArmState
from franka_experiments.nodes.mpc_commander import MPCCommander
from franka_experiments.utils.arm_forecast import N_ROBOT, TAU_GRID, mode_profiles
from franka_experiments.utils.constants import FR3_JOINT_NAMES
from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg

Q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])     # q_home of mpc.yaml
QD = np.array([0.2, -0.1, 0.05, 0.3, -0.2, 0.1, -0.15])
U_OWN = np.array([1.0, -0.5, 0.2, 0.0, 0.3, -0.4, 0.25])
U_SAFE = np.array([-2.0, 0.5, 0.0, 1.0, -0.3, 0.2, -0.1])
NOW = 100.0


class Clock:
    def __init__(self, t):
        self.t = t

    def now(self):
        return Time(nanoseconds=int(round(self.t * 1e9)), clock_type=ClockType.ROS_TIME)


class Sink:
    def publish(self, msg):
        pass


@pytest.fixture(scope='module')
def context():
    ctx = rclpy.Context()
    rclpy.init(context=ctx, domain_id=89)
    yield ctx
    rclpy.shutdown(context=ctx)


def make_node(context, **params):
    node = MPCCommander(context=context,
                        parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    node.destroy_timer(node.timer)
    node.pub = node.sp_pub = node.plan_pub = node.diag_pub = Sink()
    clock = Clock(NOW)
    node.get_clock = lambda: clock
    return node, clock


def one_cycle(node, clock, safe_age=None):
    """A fresh joint state, a fixed task preview at the current TCP and, if safe_age is not
    None, a shield output received safe_age seconds ago; then one control_loop."""
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=QD.tolist())
    node.latest_joint_state = (js, clock.now())
    node.latest_q = (np.array(js.position), np.array(js.velocity))
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(node.robot.tcp_position(Q), (40, 1)))
    node.latest_task_trajectory = (preview, clock.now())
    if safe_age is not None:
        received = Clock(clock.t - safe_age).now()
        node.latest_qddot_safe = (Float64MultiArray(data=U_SAFE.tolist()), received)
    node.u_prev = U_OWN.copy()
    node.control_loop()


@pytest.mark.parametrize('delay', [0.0, 0.018])
def test_the_plan_starts_from_the_state_predicted_to_t0(context, delay):
    node, clock = make_node(context, input_delay_s=delay)
    one_cycle(node, clock)
    p = node.problem
    assert np.allclose(p.q0, Q + delay * QD + 0.5 * delay ** 2 * U_OWN)
    assert np.allclose(p.qd0, QD + delay * U_OWN)
    assert np.allclose(p.u_prev, U_OWN) and p.diag.solved
    node.destroy_node()


@pytest.mark.parametrize('safe_age, in_force', [(0.002, U_SAFE), (0.2, U_OWN), (None, U_OWN)])
def test_the_q_ddot_in_force_is_the_shields_while_fresh(context, safe_age, in_force):
    node, clock = make_node(context, input_delay_s=0.018)
    one_cycle(node, clock, safe_age)
    p = node.problem
    assert np.allclose(p.u_prev, in_force)
    assert np.allclose(p.qd0, QD + 0.018 * in_force)
    node.destroy_node()


def test_without_a_shield_topic_the_q_ddot_is_always_ours(context):
    node, clock = make_node(context, qddot_safe_topic='')
    assert not hasattr(node, 'qddot_safe_sub')
    one_cycle(node, clock)
    assert np.allclose(node.problem.u_prev, U_OWN)
    node.destroy_node()


def test_the_preview_is_sampled_from_t0(context, monkeypatch):
    from franka_experiments.nodes import mpc_commander
    node, clock = make_node(context, input_delay_s=0.018)
    asked = []
    sample = mpc_commander.sample_task_reference
    monkeypatch.setattr(mpc_commander, 'sample_task_reference', lambda msg, t: asked.append(t) or sample(msg, t))
    one_cycle(node, clock)
    assert np.allclose(asked[0], NOW + 0.018 + node.dt * np.arange(0, node.problem.n_steps + 1))
    node.destroy_node()


def moving_then_still_cycle(node, clock, speed, s_dot=None):
    """One control_loop on a preview that moves along x at speed [m/s] for 0.25 s, then stands
    still; with s_dot, a task clock received now with that rate. Returns w_position per step (the
    posture's term is told apart by its reference q_home)."""
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=QD.tolist())
    node.latest_joint_state = (js, clock.now())
    node.latest_q = (np.array(js.position), np.array(js.velocity))
    t = 0.01 * np.arange(80)
    path = node.robot.tcp_position(Q) + np.outer(speed * np.minimum(t, 0.25), [1.0, 0.0, 0.0])
    preview = make_ee_trajectory_msg(node.ee_frame, 80, 0.01)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), path)
    node.latest_task_trajectory = (preview, clock.now())
    if s_dot is not None:
        node.latest_task_clock = (Float64MultiArray(data=[1.0, s_dot, 0.0]), clock.now())
    weights = []
    add = node.problem.add_tracking_term
    # the task term, not the posture's (6x6 too on the 6-joint iisy: told apart by its reference q_home)
    node.problem.add_tracking_term = lambda k, C, r, W, **kw: (
        weights.append(W[0, 0]) if not np.array_equal(r, node.q_home) else None, add(k, C, r, W, **kw))
    node.control_loop()
    node.problem.add_tracking_term = add
    return np.array(weights)


def test_the_position_weight_is_the_same_at_every_step_by_default(context):
    node, clock = make_node(context, input_delay_s=0.0)
    assert np.allclose(moving_then_still_cycle(node, clock, 0.2), node.settings.w_position)
    node.destroy_node()


@pytest.mark.parametrize('speed, s_dot', [(0.2, None), (0.1, 0.5)])
def test_the_position_weight_drops_where_the_task_moves(context, speed, s_dot):
    """Steps 1-5 move at 0.2 m/s of task speed (the preview's over the clock rate), 6-10 stand."""
    node, clock = make_node(context, input_delay_s=0.0, transit_scale=0.2, stop_speed=0.05)
    w = moving_then_still_cycle(node, clock, speed, s_dot) / node.settings.w_position
    assert np.allclose(w[:5], 0.2, atol=1e-3) and np.allclose(w[5:], 1.0)
    node.destroy_node()


def test_with_the_clock_stalled_the_last_weights_are_held(context):
    """s_dot below 0.1: the preview stands still because the task waits, not because it stops."""
    node, clock = make_node(context, input_delay_s=0.0, transit_scale=0.2)
    held = np.linspace(0.2, 1.0, node.problem.n_steps)
    node.position_scale = held.copy()
    w = moving_then_still_cycle(node, clock, 0.0, s_dot=0.02) / node.settings.w_position
    assert np.allclose(w, held)
    node.destroy_node()


def test_an_input_delay_of_a_whole_step_is_rejected(context):
    with pytest.raises(ValueError, match='input_delay_s'):
        MPCCommander(context=context, parameter_overrides=[Parameter('input_delay_s', value=0.05)])


@pytest.mark.parametrize('params', [dict(human_mode='neural'), dict(margin_mode='wide')])
def test_an_unknown_mode_is_rejected(context, params):
    with pytest.raises(ValueError, match='must be'):
        MPCCommander(context=context, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


def arm_near_tcp(node, clock, sigma=0.0):
    """The HumanArmState of an arm right next to the TCP, captured 0.1 s ago, with velocity sigma
    (isotropic) in the Kalman covariance. A straight arm from 25 cm off, ending at 15 cm."""
    msg = HumanArmState()
    msg.header.stamp = Clock(clock.t - 0.1).now().to_msg()
    tcp = node.robot.tcp_position(Q)
    for i, name in enumerate(('shoulder', 'elbow', 'wrist', 'hand')):
        point = getattr(msg, name)
        point.x, point.y, point.z = tcp + [0.0, 0.15 + 0.03 * (3 - i), 0.0]
    msg.velocity_covariance = (sigma ** 2 * np.eye(3)).ravel().tolist() * 4
    msg.keypoint_valid = msg.measured = [True] * 4
    return msg


def human_cycle(node, clock, **arm):
    """One cycle with an arm next to the TCP; the margins handed to the QP, per step."""
    margins = []
    set_rows = node.problem.set_human_rows
    node.problem.set_human_rows = lambda k, a, d, m, q, branch=0, push=None, d_rate=None: margins.append(list(m)) or set_rows(k, a, d, m, q, branch, push, d_rate)
    side = node.active_sides[-1]    # the right arm, if both: the left one goes through the model mirrored
    node.arm_state_cb(arm_near_tcp(node, clock, **arm), side=side)
    one_cycle(node, clock)
    assert margins
    return side, margins


@pytest.mark.parametrize('enabled', [False, True])
def test_the_arm_rows_move_with_the_arm_in_the_fast_re_solves(context, enabled):
    """arm_d_rate: an arm closing on the robot at 0.5 m/s gives its rows d_rate = −n̂ᵀv < 0 (≈ −0.5 head-on), as a moving
    sphere's, so the fast re-solves move them; off, they stay where the build put them (0)."""
    node, clock = make_node(context, arm_d_rate=enabled, prediction_cap_s=0.3)   # the forecast stops short of the point
    rates = []
    set_rows = node.problem.set_human_rows
    node.problem.set_human_rows = lambda k, a, d, m, q, branch=0, push=None, d_rate=None: rates.extend(d_rate) or set_rows(k, a, d, m, q, branch, push, d_rate)
    msg = arm_near_tcp(node, clock)
    for name in ('shoulder', 'elbow', 'wrist', 'hand'):
        getattr(msg, f'{name}_vel').y = -0.5      # the arm is on the +y side of the TCP: toward it
    node.arm_state_cb(msg, side=node.active_sides[-1])
    one_cycle(node, clock)
    assert rates
    if enabled:
        assert max(rates) <= 1e-9 and min(rates) > -0.5 - 1e-6   # 0 where the arm passes alongside the point
        assert min(rates) < -0.3
    else:
        assert rates == [0.0] * len(rates)
    node.destroy_node()


def test_every_arm_state_reaches_its_forecaster(context):
    node, clock = make_node(context)
    side = node.active_sides[0]
    msg = arm_near_tcp(node, clock)
    node.arm_state_cb(msg, side=side)
    forecaster = node.humans.forecasters[side]
    assert forecaster.positions[3, 1] == pytest.approx(msg.hand.y)
    assert forecaster.history[-1][0] == pytest.approx(clock.t - 0.1)
    node.destroy_node()


def test_sigma_margin_until_the_conformal_one_is_calibrated(context):
    sigma_node, clock = make_node(context)
    _, sigma_margins = human_cycle(sigma_node, clock, sigma=0.05)
    sigma_node.destroy_node()
    node, clock = make_node(context, margin_mode='conformal')
    _, margins = human_cycle(node, clock, sigma=0.05)
    assert np.allclose(margins, sigma_margins)
    assert 0.0 < np.max(margins) <= node.humans.margin_max
    node.destroy_node()


def test_the_conformal_margin_replaces_sigma_capped_at_margin_max(context):
    node, clock = make_node(context, margin_mode='conformal')
    side = node.active_sides[-1]
    conformal = node.humans.forecasters[side].conformal
    conformal.quantile, conformal.largest = 0.5, 10.0
    _, margins = human_cycle(node, clock, sigma=0.05)
    # k = 0.5 on the arm's σ(τ): it grows along the plan, from the velocity's covariance
    assert np.all(np.diff(np.array(margins)[:, 0]) > 0.0)
    assert margins[-1][0] == pytest.approx(0.5 * 0.05 * (0.1 + node.input_delay_s + node.problem.n_steps * node.dt), rel=0.02)
    conformal.quantile, conformal.largest = 100.0, 1000.0
    _, margins = human_cycle(node, clock, sigma=0.05)
    assert all(m == pytest.approx(node.humans.margin_max) for step in margins for m in step)
    node.destroy_node()


def fake_model_file(tmp_path, modes=1):
    """A network of zeros whose biases move every keypoint of mode m along +y by 5·(m+1) cm at every τ, with
    the first mode the most probable."""
    lags = np.arange(0, 30, 2)
    n_in = 28 * len(lags) + 13
    n_tau, n_out = len(TAU_GRID), modes * (len(TAU_GRID) * 12 + 1)
    bias = np.zeros(n_out)
    displacement = bias[:modes * n_tau * 12].reshape(modes, n_tau, 4, 3)
    for m in range(modes):
        displacement[m, :, :, 1] = 0.05 * (m + 1)
    bias[modes * n_tau * 12:modes * n_tau * 12 + modes] = -np.arange(modes)
    path = str(tmp_path / 'model.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=lags, n_layers=1, n_modes=modes, profiles=np.zeros((modes, n_tau)),
             weight0=np.zeros((n_out, n_in)), bias0=bias)
    return path


def test_human_mode_learned_loads_the_model(context, tmp_path):
    node, clock = make_node(context, human_mode='learned', forecast_model=fake_model_file(tmp_path))
    side, _ = human_cycle(node, clock)
    forecaster = node.humans.forecasters[side]
    assert forecaster.forecast([0.3])[0, 0, 3, 1] == pytest.approx(forecaster.positions[3, 1] + 0.05)
    node.destroy_node()


def test_branches_follow_the_modes_of_the_closest_arm(context, tmp_path):
    node, clock = make_node(context, human_mode='learned', forecast_model=fake_model_file(tmp_path, modes=2), n_branches=2, branch_step=2)
    calls = []
    set_rows = node.problem.set_human_rows
    node.problem.set_human_rows = lambda k, a, d, m, q, branch=0, push=None, d_rate=None: calls.append((branch, k, list(d))) or set_rows(k, a, d, m, q, branch, push, d_rate)
    side = node.active_sides[-1]
    node.arm_state_cb(arm_near_tcp(node, clock), side=side)
    one_cycle(node, clock)
    assert {branch for branch, _, _ in calls} == {0, 1}
    # Mode 1 is 5 cm further along +y than mode 0, away from the TCP: its rows see more distance
    d = {branch: min(min(values) for b, k, values in calls if b == branch and k == 1) for branch in (0, 1)}
    assert d[1] > d[0] + 0.01
    assert node.problem.weights == pytest.approx(node.humans.forecasters[side].probabilities)
    assert node.problem.diag.solved
    node.destroy_node()


def test_branches_without_a_learned_forecast_are_refused(context):
    with pytest.raises(ValueError, match='several modes'):
        MPCCommander(context=context, parameter_overrides=[Parameter('n_branches', value=2)])


def test_the_table_rows_hold_the_lowest_control_points(context):
    """table_points rows per step, on the points lowest at the linearisation, bounded by the table."""
    node, clock = make_node(context, table_points=2, table_height=0.1, table_margin=0.05)
    one_cycle(node, clock)
    p = node.problem
    R = p.rows['table']
    assert np.all(np.isfinite(p.l[R])) and R.stop - R.start == 2 * p.n_steps
    node.destroy_node()
    node, clock = make_node(context, table_points=0)
    one_cycle(node, clock)
    assert 'table' not in node.problem.rows and node.problem.diag.solved
    node.destroy_node()


@pytest.mark.parametrize('cap, expected', [(0.1, 0.1), (0.0, 0.5)])
def test_the_orientation_error_is_capped_at_rot_err_max(context, cap, expected):
    """A preview tilted 0.5 rad from the TCP: the tracking term sees e_R of at most rot_err_max."""
    from scipy.spatial.transform import Rotation
    node, clock = make_node(context, input_delay_s=0.0, rot_err_max=cap)
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=[0.0] * 7)
    node.latest_joint_state = (js, clock.now())
    node.latest_q = (np.array(js.position), np.array(js.velocity))
    node.robot.kinematics(Q)
    R_tcp = node.robot.kin.data.oMf[node.robot.ee_frame_id].rotation
    tilted = (Rotation.from_rotvec([0.5, 0.0, 0.0]) * Rotation.from_matrix(R_tcp)).as_quat()
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(node.robot.tcp_position(Q), (40, 1)),
                           orientations=np.tile(tilted, (40, 1)))
    node.latest_task_trajectory = (preview, clock.now())
    terms = []
    add = node.problem.add_tracking_term
    node.problem.add_tracking_term = lambda k, C, r, W, **kw: (terms.append((k, C, r)) if W.shape[0] == 6 else None,
                                                              add(k, C, r, W, **kw))
    node.control_loop()
    k, C, r = terms[0]
    q_bar = node.problem.rollout(node.problem.q0, node.problem.qd0, np.zeros(node.problem.nu))[0][0]
    e_R = -r[3:] + C[3:] @ q_bar           # r = −e_R − J_ω q̄, C = −J_ω
    assert np.linalg.norm(e_R) == pytest.approx(expected, abs=0.01)
    node.destroy_node()


@pytest.mark.parametrize('speed', [0.15, 0.0])
def test_the_lag_closes_at_most_at_rejoin_speed(context, speed):
    """The preview 0.3 m from the TCP: by step k the tracking target closes at most rejoin_speed·k·dt
    of that lag (rejoin_speed 0 = the reference itself)."""
    node, clock = make_node(context, input_delay_s=0.0, rejoin_speed=speed)
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=[0.0] * 7)
    node.latest_joint_state = (js, clock.now())
    node.latest_q = (np.array(js.position), np.array(js.velocity))
    node.robot.kinematics(Q)
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(),
                           np.tile(node.robot.tcp_position(Q) + np.array([0.0, 0.0, 0.3]), (40, 1)))
    node.latest_task_trajectory = (preview, clock.now())
    terms = []
    add = node.problem.add_tracking_term
    node.problem.add_tracking_term = lambda k, C, r, W, **kw: (terms.append((k, C, r)) if W.shape[0] == 6 else None,
                                                              add(k, C, r, W, **kw))
    node.control_loop()
    p = node.problem
    q_bar = p.rollout(p.q0, p.qd0, np.zeros(p.nu))[0]
    for k, C, r in terms[0:2 * p.n_steps:2]:     # the task term of each step (the posture term follows it)
        e_p = r[:3] - C[:3] @ q_bar[k - 1]    # r = e_p + J_v q̄, C = J_v
        expected = min(0.3, speed * k * p.dt) if speed > 0.0 else 0.3
        assert np.linalg.norm(e_p) == pytest.approx(expected, abs=0.01)
    node.destroy_node()


def _depth_msg(points):
    """MultiLinkDistance with one valid link per (distance, obstacle point)."""
    from franka_msgs.msg import LinkDistance, MultiLinkDistance
    from geometry_msgs.msg import Point
    msg = MultiLinkDistance()
    for entry in points:
        d, (x, y, z) = entry[:2]
        robot = entry[2] if len(entry) > 2 else (x, y, z + 0.3)
        link = LinkDistance(distance=float(d), valid=True)
        link.closest_point_human = Point(x=float(x), y=float(y), z=float(z))
        link.closest_point_robot = Point(x=float(robot[0]), y=float(robot[1]), z=float(robot[2]))
        msg.links.append(link)
    return msg


def test_depth_points_skip_the_table_far_and_stale_and_merge_duplicates(context):
    node, clock = make_node(context, depth_topic='/test/per_link_distances', depth_points_max=3)
    near = [(0.10, (0.1, 0.5, 0.4)), (0.11, (0.105, 0.5, 0.4)), (0.2, (0.3, 0.5, 0.5)),
            (0.05, (0.0, 0.5, 0.0)),            # the table (z below table_height + depth_table_band)
            (1.5, (0.0, 1.5, 0.5)),             # far
            (0.3, (0.4, 0.4, 0.5)), (0.35, (0.5, 0.4, 0.5))]
    node.obstacles.latest_depth = (_depth_msg(near), clock.now())
    pts = node.obstacles.depth_points(clock.now())
    assert pts.shape == (3, 11)                  # the 4 kept merge to 3 distinct, capped at 3
    assert np.allclose(pts[0, :3], [0.1, 0.5, 0.4]) and np.all(pts[:, 2] > 0.1)
    clock.t += 0.3                              # older than depth_max_age_s
    assert node.obstacles.depth_points(clock.now()).shape == (0, 11)
    node.destroy_node()


def test_a_depth_point_near_the_arm_becomes_a_distance_row(context):
    node, clock = make_node(context, depth_topic='/test/per_link_distances', human_enabled=False)
    cp = node.robot.kinematics(Q)[3][0]['position']
    node.obstacles.latest_depth = (_depth_msg([(0.05, cp + np.array([0.0, 0.0, 0.2]), cp)]), clock.now())
    one_cycle(node, clock)
    assert node.problem.diag.solved and node.problem.diag.human_rows >= 1
    node.destroy_node()
    node, clock = make_node(context, depth_topic='', human_enabled=False)
    one_cycle(node, clock)
    assert node.problem.diag.human_rows == 0
    node.destroy_node()


def test_the_workspace_rows_are_set_on_the_tool_points(context):
    node, clock = make_node(context, workspace_rows=True)
    one_cycle(node, clock)
    p = node.problem
    R = p.rows['ws']
    assert R.stop - R.start == 6 * len(p.nodes) and np.all(np.isfinite(p.l[R]))
    flange, tcp = node.robot.kinematics(Q)[5][0]
    assert tcp[2] < flange[2]                   # the TCP hangs below the flange at q_home
    assert np.allclose(tcp, node.robot.tcp_position(Q))
    assert p.diag.solved and p.diag.max_slack < 1e-3
    node.destroy_node()


@pytest.mark.parametrize('match, expected', [(True, 0.05), (False, None)])
def test_the_depth_sphere_gives_the_cbfs_distance_at_the_seen_pose(context, match, expected):
    """A control point 0.30 m from an obstacle point that the CBF reads at 0.05 m (blind band taken off): with
    depth_match_cbf the MPC's gap at that pose is the CBF's 0.05, without it the plain geometric gap."""
    # depth_inflation_max above the 0.3 − 0.05 − r_c here (the FR3's control points are thinner than the iisy's)
    node, clock = make_node(context, depth_topic='/test/per_link_distances', depth_match_cbf=match,
                            depth_inflation_max=0.5)
    cps = node.robot.kinematics(Q)[3]
    radii = np.array([cp['radius'] for cp in cps])
    centres = np.array([cp['position'] for cp in cps])
    # a control point with no other at its centre (the FR3's capsules share their end points)
    i = next(i for i in range(len(cps)) if np.sum(np.linalg.norm(centres - centres[i], axis=1) < 1e-6) == 1)
    c = centres[i]
    depth = np.array([[*(c + [0.0, 0.0, 0.3]), *c, 0.05, 0.0, 0.0, 0.0, 0.0]])
    sphere = node.obstacles.depth_spheres(depth, cps, radii)[0]
    gap = np.linalg.norm(c - sphere[:3]) - radii[i] - sphere[3]
    assert gap == pytest.approx(expected if expected is not None else 0.3 - radii[i], abs=1e-6)
    node.destroy_node()


@pytest.mark.parametrize('frames, expected', [(0, 0.0), (7, 0.0), (8, 0.5)])
def test_the_depth_velocity_waits_for_the_cbfs_frames(context, frames, expected):
    """A track younger than depth_velocity_min_frames (8, the CBF's obstacle_velocity_min_frames) moves nothing."""
    node, clock = make_node(context, depth_topic='/test/per_link_distances')
    msg = _depth_msg([(0.10, (0.1, 0.5, 0.4))])
    msg.links[0].frames_seen = frames
    msg.links[0].obstacle_velocity.y = 0.5
    node.obstacles.latest_depth = (msg, clock.now())
    assert node.obstacles.depth_points(clock.now())[0, 8] == pytest.approx(expected)
    node.destroy_node()


def test_the_early_push_skips_the_depth_points(context):
    """Known spheres keep the push, depth points only their hard row (their distance holds the blind band)."""
    node, clock = make_node(context, depth_topic='/test/per_link_distances', static_spheres=[0.0, 0.5, 0.0, 0.05])
    cps = node.robot.kinematics(Q)[3]
    radii = np.array([cp['radius'] for cp in cps])
    points = np.array([cp['position'] for cp in cps])
    far = np.array([[9.0, 9.0, 9.0, 0.0, 0, 0, 0, 0.0]])
    near = np.array([[*(points[-1] + [0.0, 0.0, -0.15]), 0.0, 0, 0, 0, 0.0]])
    assert all(row[3] for row in node.obstacles.sphere_rows(cps, points, radii, 0.0, far))
    node.obstacles.spheres = (np.zeros((0, 4)), np.zeros((0, 3)))
    rows = node.obstacles.sphere_rows(cps, points, radii, 0.0, near)
    assert rows and not any(row[3] for row in rows)
    node.destroy_node()


@pytest.mark.parametrize('speed, use, expected_shift', [(0.5, True, 0.15), (0.5, False, 0.0), (0.1, True, 0.0)])
def test_a_moving_depth_point_is_planned_where_it_goes(context, speed, use, expected_shift):
    """An obstacle moving at speed along y: node k sees it at o + v·min(age + k·dt, prediction_cap_s 0.3), v = 0
    below velocity_deadband (0.15) or without depth_velocity."""
    node, clock = make_node(context, depth_topic='/test/per_link_distances', depth_velocity=use, depth_match_cbf=False,
                            prediction_cap_s=0.3)
    cps = node.robot.kinematics(Q)[3]
    radii = np.array([cp['radius'] for cp in cps])
    c = cps[0]['position']
    o = c + np.array([0.0, 0.25, 0.0])
    depth = node.obstacles.depth_spheres(np.array([[*o, *c, 0.2, 0.0, speed, 0.0, 0.0]]), cps, radii)
    rows_now = node.obstacles.sphere_rows(cps, np.array([c]), radii[:1], 0.0, depth)
    rows_far = node.obstacles.sphere_rows(cps, np.array([c]), radii[:1], 1.0, depth)    # beyond the cap: 0.3 s
    assert rows_now[0][0] == pytest.approx(0.25 - radii[0], abs=1e-6)
    assert rows_far[0][0] - rows_now[0][0] == pytest.approx(expected_shift, abs=1e-6)
    node.destroy_node()


@pytest.mark.parametrize('age, expected_shift', [(0.0, 0.0), (0.04, 0.02), (1.0, 0.1)])
def test_a_moving_sphere_is_planned_from_when_its_state_arrived(context, age, expected_shift):
    """A sphere moving at 0.5 m/s toward a control point: node k sees it at c + v·(age + t_ahead), the age of its
    state capped at sphere_age_max_s (0.2 s). Without the age the plan saw it 35-50 ms late (I2_mpc250_sphP, 19/11)."""
    node, clock = make_node(context, static_spheres=[0.0, 0.0, 0.0, 0.05])
    cps = node.robot.kinematics(Q)[3]
    radii = np.array([cp['radius'] for cp in cps])
    c = cps[0]['position']
    node.obstacles.spheres = (np.array([[*(c + [0.0, 0.30, 0.0]), 0.05]]), np.array([[0.0, -0.5, 0.0]]))
    base = node.obstacles.sphere_rows(cps, np.array([c]), radii[:1], 0.05)[0][0]
    rows = node.obstacles.sphere_rows(cps, np.array([c]), radii[:1], 0.05, None, min(age, node.obstacles.sphere_age_max_s))
    assert base - rows[0][0] == pytest.approx(expected_shift, abs=1e-6)
    node.destroy_node()


def test_the_sphere_age_is_counted_from_its_message(context):
    """sphere_cb stamps the arrival; control_loop measures the age from there."""
    node, clock = make_node(context, sphere_topic='/test/sphere')
    node.sphere_cb(Float64MultiArray(data=[0.0, 0.5, 0.3, 0.05, 0.0, -0.4, 0.0]))
    assert node.obstacles.sphere_received is not None and node.obstacles.spheres[1][0, 1] == pytest.approx(-0.4)
    node.destroy_node()


def test_the_self_collision_gaps_are_the_cbfs(context):
    """The MPC's capsule pairs are the CBF's (franka_description's *_sc capsules, fr3_control.yaml's exclusions),
    and the gaps it computes at q_home match an independent computation on the *_sc model."""
    import os
    import pinocchio as pin
    from franka_experiments.utils.distance_utils import load_robot_config
    from franka_experiments.utils.kinematics import build_urdf_with_sc
    from franka_experiments.utils.self_collision import build_capsule_pairs, parse_sc_capsules, segment_segment_closest
    with open(build_urdf_with_sc(hand=True, safety_distance=0.0)) as fh:
        xml = fh.read()
    caps = parse_sc_capsules(xml)
    control = load_robot_config(os.path.join(os.path.dirname(__file__), '..', 'config', 'fr3_control.yaml'))
    pairs = build_capsule_pairs(caps, list(control['params']['self_collision_exclude_pairs']))
    n_pairs = len(pairs)
    assert n_pairs > 10
    node, clock = make_node(context, sc_rows=n_pairs, sc_horizon=5.0)
    assert node.robot.sc_pairs == pairs
    a, gaps = node.robot.kinematics(Q)[6]
    assert a.shape == (n_pairs, 7) and np.all(np.diff(gaps) >= 0)
    model = pin.buildModelFromXML(xml)
    data = model.createData()
    q = pin.neutral(model)
    for name, value in zip(FR3_JOINT_NAMES, Q):
        q[model.joints[model.getJointId(name)].idx_q] = value
    pin.framesForwardKinematics(model, data, q)
    expected = []
    for i, j in node.robot.sc_pairs:
        Mi, Mj = data.oMf[model.getFrameId(caps[i].frame)], data.oMf[model.getFrameId(caps[j].frame)]
        _, _, dist = segment_segment_closest(Mi.act(np.asarray(caps[i].p1)), Mi.act(np.asarray(caps[i].p2)),
                                             Mj.act(np.asarray(caps[j].p1)), Mj.act(np.asarray(caps[j].p2)))
        expected.append(dist - caps[i].radius - caps[j].radius)
    assert np.allclose(np.sort(expected), gaps, atol=1e-6)
    node.destroy_node()


def test_self_collision_rows_only_within_the_horizon(context):
    """At q_home every pair is farther than sc_horizon: no rows; the QP is still solved."""
    node, clock = make_node(context, sc_rows=4)
    a, gaps = node.robot.kinematics(Q)[6]
    assert len(gaps) == 0
    one_cycle(node, clock)
    assert node.problem.diag.solved and np.all(np.isinf(node.problem.l[node.problem.rows['sc']]))
    node.destroy_node()


# ── Fast re-solve between two builds (fast_rate_hz) ────────────────────────────────────────────────

def _fast_node(context, **params):
    """trust_region and slew_max off: with them the plan is still moving towards its optimum tick by tick,
    so a re-solve does not give it back (the property tested here is the consistency of refresh)."""
    params = dict(dict(trust_region=0.0, slew_max=0.0), **params)
    node, clock = make_node(context, fast_rate_hz=200.0, input_delay_s=0.0, fast_input_delay_s=0.0, **params)
    node.destroy_timer(node.fast_timer)
    return node, clock


def _fast_tick(node, clock, q, qd, after):
    clock.t += after
    node.latest_joint_state = (JointState(name=list(FR3_JOINT_NAMES), position=list(q), velocity=list(qd)), clock.now())
    node.latest_q = (np.array(q), np.array(qd))
    node.fast_loop()


def _settled(context, builds=8):
    """A node after some builds of a calm task (the TCP target 3 cm away, the arm at rest at first, following each
    u for dt): its plan is a converged one. Returns the node, its clock and the state at the last build."""
    node, clock = _fast_node(context)
    q, qd = Q.copy(), np.zeros(7)
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    target = node.robot.tcp_position(Q) + np.array([0.03, 0.0, 0.0])
    for i in range(builds):
        if i:
            u = node.u_prev
            q, qd = q + node.dt * qd + 0.5 * node.dt ** 2 * u, qd + node.dt * u
            clock.t += node.dt
        node.latest_joint_state = (JointState(name=list(FR3_JOINT_NAMES), position=q.tolist(), velocity=qd.tolist()),
                                   clock.now())
        node.latest_q = (q.copy(), qd.copy())
        fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(target, (40, 1)))
        node.latest_task_trajectory = (preview, clock.now())
        node.control_loop()
    return node, clock, q, qd


def test_a_fast_tick_at_the_build_gives_back_its_plan(context):
    """At the build's instant and state the re-solve is the build's QP: the same plan, the same u_0."""
    node, clock, q, qd = _settled(context)
    U_build, u0 = node.U.copy(), node.u_prev.copy()
    node.u_prev = node.problem.x_ref[14:].copy()     # the q̈ in force at the build (since then it is u_0)
    _fast_tick(node, clock, q, qd, 0.0)
    assert node.fast_problem.fast and node.fast_problem.diag.solved
    assert np.allclose(node.U, U_build, atol=1e-6) and np.allclose(node.u_prev, u0, atol=1e-6)
    node.destroy_node()


def test_a_fast_tick_on_the_planned_state_stays_near_the_plan(context):
    """10 ms later on the planned state: near the plan shifted by 0.2 steps (not equal: the 50 ms grid moves)."""
    node, clock, q, qd = _settled(context)
    U_build, u0 = node.U.copy(), node.u_prev.copy()
    t = 0.01
    _fast_tick(node, clock, q + t * qd + 0.5 * t ** 2 * u0, qd + t * u0, t)
    expected = node.problem.shift_plan(U_build, t / node.dt)
    assert np.abs(node.U[:7] - expected[:7]).max() < 0.25 * np.abs(u0).max()
    node.destroy_node()


def test_a_fast_tick_answers_a_disturbance_at_once(context):
    """A joint pushed off the plan: the fast tick's u_0 already corrects it, before the next build."""
    node, clock, q, qd = _settled(context)
    U_build, t_solve, t_plan, u0 = node.U.copy(), node.t_solve, node.t_plan, node.u_prev.copy()
    t = 0.01
    q1, qd1 = q + t * qd + 0.5 * t ** 2 * u0, qd + t * u0
    _fast_tick(node, clock, q1, qd1, t)
    u_on_plan = node.u_prev.copy()
    node.U, node.t_solve, node.t_plan, node.u_prev = U_build, t_solve, t_plan, u0   # back to the build's plan
    clock.t -= t
    _fast_tick(node, clock, q1, qd1 + np.array([0.3, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]), t)
    # brakes the pushed joint at once (a build would wait up to dt): by 0.46 rad/s² with w_jerk 0.01, 0.23 with
    # mpc.yaml's 0.02 (19/11/2026), as 1/w_jerk: the first step's jerk weight w_jerk/(dt·tick) holds it
    assert node.u_prev[0] < u_on_plan[0] - 0.15
    node.destroy_node()


def test_no_fast_tick_without_a_recent_build(context):
    node, clock = _fast_node(context)
    sent = []
    node.pub = type('P', (), {'publish': lambda self, m: sent.append(list(m.data))})()
    _fast_tick(node, clock, Q, QD, 0.01)          # no build yet
    assert not sent
    one_cycle(node, clock)
    sent.clear()
    _fast_tick(node, clock, Q, QD, 0.11)          # older than 2·dt, within the watchdog + a period: still re-solved
    assert sent and node.fast_ready
    sent.clear()
    _fast_tick(node, clock, Q, QD, node.fast_max_build_age_s + 0.01)   # past it: no tick
    assert not sent and not node.fast_ready
    node.destroy_node()


def test_build_rate_bounds(context):
    """build_rate_hz: at least 1/dt (0 = 1/dt), and the fast rate must stay above it."""
    with pytest.raises(ValueError):
        MPCCommander(context=context, parameter_overrides=[Parameter('build_rate_hz', value=10.0)])
    with pytest.raises(ValueError):
        MPCCommander(context=context, parameter_overrides=[Parameter('build_rate_hz', value=50.0),
                                                           Parameter('fast_rate_hz', value=40.0)])
    node = MPCCommander(context=context, parameter_overrides=[Parameter('build_rate_hz', value=50.0),
                                                              Parameter('fast_rate_hz', value=250.0)])
    assert node.build_period == pytest.approx(0.02) and node.timer.timer_period_ns == 20_000_000
    node.destroy_node()


def test_the_fast_tick_re_solves_a_copy_of_the_build(context):
    """The fast ticks work on their own copy of the last solved QP: the next build reuses `problem` meanwhile."""
    node, clock, q, qd = _settled(context)
    assert node.fast_problem is not None and node.fast_problem is not node.problem
    assert np.array_equal(node.fast_problem.H, node.problem.H)
    node.destroy_node()


def test_in_the_build_process_a_solved_build_leaves_the_command_to_the_fast_tick(context):
    """fast_takes_command (the child's node): a solved build hands its QP over without publishing (its u_0 is older
    than the ticks'); without a plan (stale state) the build still brakes and publishes."""
    node, clock = _fast_node(context)
    node.fast_takes_command = True
    sent = []
    node.pub = type('P', (), {'publish': lambda self, m: sent.append(list(m.data))})()
    one_cycle(node, clock)
    assert node.fast_ready and not sent
    _fast_tick(node, clock, Q, QD, 0.004)
    assert len(sent) == 1
    sent.clear()
    clock.t += 1.0                                  # the joint state is now stale: the build brakes
    node.control_loop()
    assert len(sent) == 1 and not node.fast_ready
    node.destroy_node()


def test_build_process_needs_the_fast_re_solve(context):
    with pytest.raises(ValueError):
        MPCCommander(context=context, parameter_overrides=[Parameter('build_process', value=True)])


def test_build_process_round_trip(context):
    """A real child process: the node sends the inputs, installs the child's QP and plan, its fast tick publishes;
    a dead child makes the next dispatch brake."""
    import time as _time
    node, clock = make_node(context, fast_rate_hz=250.0, build_rate_hz=50.0, build_process=True)
    node.destroy_timer(node.fast_timer)
    sent = []
    node.pub = type('P', (), {'publish': lambda self, m: sent.append(list(m.data))})()
    try:
        deadline = _time.time() + 60.0
        while not node.worker_ready and _time.time() < deadline:
            node._poll_worker(); _time.sleep(0.05)
        assert node.worker_ready
        js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=QD.tolist())
        node.latest_joint_state, node.latest_q = (js, clock.now()), (Q.copy(), QD.copy())
        preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
        fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(node.robot.tcp_position(Q), (40, 1)))
        node.latest_task_trajectory = (preview, clock.now())
        if node.active_sides:          # an arm state goes to the child's forecaster (clock types must match there)
            node.arm_state_cb(arm_near_tcp(node, clock), side=node.active_sides[-1])
        node.dispatch_build()
        assert node.worker_busy
        deadline = _time.time() + 10.0
        while node.worker_busy and _time.time() < deadline:
            node._poll_worker(); _time.sleep(0.005)
        assert not node.worker_busy and node.worker.is_alive() and node.fast_ready and node.fast_problem is not None
        assert not sent
        clock.t += 0.004
        node.latest_joint_state, node.latest_q = (js, clock.now()), (Q.copy(), QD.copy())
        node.latest_task_trajectory = (preview, clock.now())
        node.fast_loop()
        assert len(sent) == 1
        node.worker.terminate(); node.worker.join(timeout=5.0)
        sent.clear()
        node.dispatch_build()
        assert len(sent) == 1 and not node.fast_ready          # lost planner: braked
    finally:
        node.destroy_node()


def test_fast_rate_must_be_above_the_build_rate(context):
    with pytest.raises(ValueError):
        MPCCommander(context=context, parameter_overrides=[Parameter('fast_rate_hz', value=15.0)])


def test_with_the_fast_re_solve_the_jerk_starts_from_our_own_command(context):
    """fast_rate_hz > 0: the shield's q̈ still predicts the state (it acts), but the jerk and slew terms continue our
    last command: anchored to the shield's output every tick, the MPC kept its corrections as its own and they
    added up (sim mpc_cbf/s17d_cbf_fast, 4.3 mm off the task at rest)."""
    node, clock = make_node(context, fast_rate_hz=250.0, input_delay_s=0.018)
    one_cycle(node, clock, safe_age=0.002)
    p = node.problem
    assert np.allclose(p.u_prev, U_OWN)
    assert np.allclose(p.qd0, QD + 0.018 * U_SAFE)
    node.destroy_node()


def test_parse_cpus():
    from franka_experiments.utils.config import parse_cpus
    assert parse_cpus('') == [] and parse_cpus('0-5') == [0, 1, 2, 3, 4, 5]
    assert parse_cpus('0,2, 4') == [0, 2, 4] and parse_cpus('0-1,8') == [0, 1, 8]


def test_branch_weights_set_the_lead_branch_and_floor_the_weights(context, tmp_path):
    node, clock = make_node(context, human_mode='learned', forecast_model=fake_model_file(tmp_path, modes=2), n_branches=2,
                            branch_step=2, forecast_stable_order=True, bw_enabled=True, bw_quantum=0.05,
                            bw_switch_margin=0.15)
    side = node.active_sides[-1]
    assert node.humans.forecasters[side].stable_order and node.humans.branch_weights is not None
    node.arm_state_cb(arm_near_tcp(node, clock), side=side)
    one_cycle(node, clock)
    w = node.problem.weights
    assert w.sum() == pytest.approx(1.0) and w.min() >= 0.05 - 1e-12
    assert np.allclose(w / 0.05, np.round(w / 0.05))
    # The fake model's first mode is the most probable (logits 0, -1)
    assert node.problem.lead_branch == 0 and node.problem.most_probable_branch == 0
    assert node.problem.diag.solved
    node.destroy_node()


def test_a_model_that_reads_the_robot_gets_it_at_the_images_capture(context, tmp_path):
    """Joint states for 0.3 s with joint_1 turning; the arm's image captured 0.1 s ago: the forecast reads the
    robot then (its control points, the TCP's velocity over a tracker period), not now."""
    n_in, n_out = 28 * 15 + 13 + N_ROBOT, 3 * (len(TAU_GRID) * 12 + 1)
    path = str(tmp_path / 'robot.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=np.arange(0, 30, 2), n_modes=3, n_layers=1, profiles=mode_profiles(3),
             weight0=np.zeros((n_out, n_in)), bias0=np.zeros(n_out), robot=True)
    node, clock = make_node(context, human_mode='learned', n_branches=3, forecast_model=path)
    try:
        assert node.humans.reads_robot
        w = np.array([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        q_at = lambda t: Q + w * (t - NOW)
        for k in range(76):
            clock.t = NOW - 0.3 + 0.004 * k
            node.joint_state_cb(JointState(name=list(FR3_JOINT_NAMES), position=q_at(clock.t).tolist(), velocity=w.tolist()))
        msg = arm_near_tcp(node, clock)                       # captured at NOW - 0.1
        robot = node.humans.arm_state(msg, node.active_sides[-1], clock.now())
        points, radii, tcp_velocity = robot
        expected, expected_radii = node.robot.control_points_at(q_at(NOW - 0.1))
        assert np.allclose(points, expected, atol=1e-3) and np.allclose(radii, expected_radii)
        before, _ = node.robot.control_points_at(q_at(NOW - 0.1 - 1.0 / 30.0))
        assert np.allclose(tcp_velocity, (expected[-1] - before[-1]) * 30.0, atol=0.02)
        assert np.linalg.norm(tcp_velocity) > 0.1
    finally:
        node.destroy_node()
