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
from franka_experiments.utils.arm_forecast import TAU_GRID
from franka_experiments.utils.constants import FR3_JOINT_NAMES
from franka_experiments.utils.human_utils import fill_ee_trajectory_msg, make_ee_trajectory_msg

Q = np.array([0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])
QD = np.array([0.2, -0.1, 0.05, 0.3, -0.2, 0.1, 0.0])
U_OWN = np.array([1.0, -0.5, 0.2, 0.0, 0.3, -0.4, 0.1])
U_SAFE = np.array([-2.0, 0.5, 0.0, 1.0, -0.3, 0.2, 0.0])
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
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(node.tcp_position(Q), (40, 1)))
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


def test_the_preview_is_sampled_from_t0(context):
    node, clock = make_node(context, input_delay_s=0.018)
    asked = []
    sample = node.sample_task_reference
    node.sample_task_reference = lambda msg, t: asked.append(t) or sample(msg, t)
    one_cycle(node, clock)
    assert np.allclose(asked[0], NOW + 0.018 + node.dt * np.arange(0, node.problem.n_steps + 1))
    node.destroy_node()


def moving_then_still_cycle(node, clock, speed, s_dot=None):
    """One control_loop on a preview that moves along x at speed [m/s] for 0.25 s, then stands
    still; with s_dot, a task clock received now with that rate. Returns w_position per step."""
    js = JointState(name=list(FR3_JOINT_NAMES), position=Q.tolist(), velocity=QD.tolist())
    node.latest_joint_state = (js, clock.now())
    t = 0.01 * np.arange(80)
    path = node.tcp_position(Q) + np.outer(speed * np.minimum(t, 0.25), [1.0, 0.0, 0.0])
    preview = make_ee_trajectory_msg(node.ee_frame, 80, 0.01)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), path)
    node.latest_task_trajectory = (preview, clock.now())
    if s_dot is not None:
        node.latest_task_clock = (Float64MultiArray(data=[1.0, s_dot, 0.0]), clock.now())
    weights = []
    add = node.problem.add_tracking_term
    node.problem.add_tracking_term = lambda k, C, r, W: (weights.append(W[0, 0]) if W.shape[0] == 6 else None,
                                                         add(k, C, r, W))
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
    tcp = node.tcp_position(Q)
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
    node.problem.set_human_rows = lambda k, a, d, m, q, branch=0: margins.append(list(m)) or set_rows(k, a, d, m, q, branch)
    side = node.active_sides[-1]    # the right arm, if both: the left one goes through the model mirrored
    node.arm_state_cb(arm_near_tcp(node, clock, **arm), side=side)
    one_cycle(node, clock)
    assert margins
    return side, margins


def test_every_arm_state_reaches_its_forecaster(context):
    node, clock = make_node(context)
    side = node.active_sides[0]
    msg = arm_near_tcp(node, clock)
    node.arm_state_cb(msg, side=side)
    forecaster = node.forecasters[side]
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
    assert 0.0 < np.max(margins) <= node.margin_max
    node.destroy_node()


def test_the_conformal_margin_replaces_sigma_capped_at_margin_max(context):
    node, clock = make_node(context, margin_mode='conformal')
    side = node.active_sides[-1]
    conformal = node.forecasters[side].conformal
    conformal.quantile, conformal.largest = 0.5, 10.0
    _, margins = human_cycle(node, clock, sigma=0.05)
    # k = 0.5 on the arm's σ(τ): it grows along the plan, from the velocity's covariance
    assert np.all(np.diff(np.array(margins)[:, 0]) > 0.0)
    assert margins[-1][0] == pytest.approx(0.5 * 0.05 * (0.1 + node.input_delay_s + node.problem.n_steps * node.dt), rel=0.02)
    conformal.quantile, conformal.largest = 100.0, 1000.0
    _, margins = human_cycle(node, clock, sigma=0.05)
    assert all(m == pytest.approx(node.margin_max) for step in margins for m in step)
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
    forecaster = node.forecasters[side]
    assert forecaster.forecast([0.3])[0, 0, 3, 1] == pytest.approx(forecaster.positions[3, 1] + 0.05)
    node.destroy_node()


def test_branches_follow_the_modes_of_the_closest_arm(context, tmp_path):
    node, clock = make_node(context, human_mode='learned', forecast_model=fake_model_file(tmp_path, modes=2), n_branches=2, branch_step=2)
    calls = []
    set_rows = node.problem.set_human_rows
    node.problem.set_human_rows = lambda k, a, d, m, q, branch=0: calls.append((branch, k, list(d))) or set_rows(k, a, d, m, q, branch)
    side = node.active_sides[-1]
    node.arm_state_cb(arm_near_tcp(node, clock), side=side)
    one_cycle(node, clock)
    assert {branch for branch, _, _ in calls} == {0, 1}
    # Mode 1 is 5 cm further along +y than mode 0, away from the TCP: its rows see more distance
    d = {branch: min(min(values) for b, k, values in calls if b == branch and k == 1) for branch in (0, 1)}
    assert d[1] > d[0] + 0.01
    assert node.problem.weights == pytest.approx(node.forecasters[side].probabilities)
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
    node.kinematics(Q)
    R_tcp = node.kin.data.oMf[node.ee_frame_id].rotation
    tilted = (Rotation.from_rotvec([0.5, 0.0, 0.0]) * Rotation.from_matrix(R_tcp)).as_quat()
    preview = make_ee_trajectory_msg(node.ee_frame, 40, 0.02)
    fill_ee_trajectory_msg(preview, clock.now().to_msg(), np.tile(node.tcp_position(Q), (40, 1)),
                           orientations=np.tile(tilted, (40, 1)))
    node.latest_task_trajectory = (preview, clock.now())
    terms = []
    add = node.problem.add_tracking_term
    node.problem.add_tracking_term = lambda k, C, r, W: (terms.append((k, C, r)) if W.shape[0] == 6 else None,
                                                         add(k, C, r, W))
    node.control_loop()
    k, C, r = terms[0]
    q_bar = node.problem.rollout(node.problem.q0, node.problem.qd0, np.zeros(node.problem.nu))[0][0]
    e_R = -r[3:] + C[3:] @ q_bar           # r = −e_R − J_ω q̄, C = −J_ω
    assert np.linalg.norm(e_R) == pytest.approx(expected, abs=0.01)
    node.destroy_node()
