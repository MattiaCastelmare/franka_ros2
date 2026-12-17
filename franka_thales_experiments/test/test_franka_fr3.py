"""What changes on the FR3 against the KUKA (1/12/2026): the Franka Hand (follow/franka_hand.py), the grasp cycle of an active
gripper (follow/grasp_cycle.py, gripper_active) and the 7-joint follower IK with its null space (nodes/ruckig_follower.py)."""
import numpy as np

from franka_thales_experiments.follow.franka_hand import FrankaHandMixin
from franka_thales_experiments.utils.robot_description import joint_names, tcp_frame, urdf_xml


class _Log:
    def info(self, *a, **k): pass
    def warn(self, *a, **k): pass


class Hand(FrankaHandMixin):
    def __init__(self):
        self.t = 100.0
        self.hand_names = ['fr3_finger_joint1', 'fr3_finger_joint2']
        self.hand_open_min, self.hand_empty, self.hand_settle_s, self.hand_present_open_s = 0.07, 0.004, 0.2, 0.8
        self.hand_width, self.hand_width_t, self.hand_moving_t = None, -1e9, -1e9
        self.hand_closed_cmd, self.hand_cmd_t, self.hand_present_since = False, -1e9, None
        self.phase, self.palm_raw, self.p_t, self.is_still = 'HOME', None, None, False
        self.fingers, self.beliefs, self.cmds = [], [], []

        class Cli:
            def service_is_ready(s): return True

            def call_async(s, request):
                from concurrent.futures import Future
                from std_srvs.srv import SetBool
                future = Future()
                future.set_result(SetBool.Response(success=True))
                return future
        self.hand_cli = Cli()

    def now(self): return self.t
    def get_logger(self): return _Log()
    def on_fingers(self, m): self.fingers.append(m.data)
    def on_belief(self, m): self.beliefs.append((int(m.data[0]), int(m.data[1])))

    def hand_cmd(self, close, why=''):
        self.cmds.append(bool(close))
        return FrankaHandMixin.hand_cmd(self, close, why)

    def joints(self, w, dt=0.05):
        from sensor_msgs.msg import JointState
        self.t += dt
        self.on_hand_joints(JointState(name=self.hand_names, position=[w / 2, w / 2]))


def test_open_hand_is_ready_and_empty():
    h = Hand()
    for _ in range(10):
        h.joints(0.08)
    h.hand_step()
    assert h.fingers[-1] is True and h.beliefs[-1] == (1, 0)


def test_closed_on_an_object_is_held_closed_on_nothing_opens_again():
    h = Hand()
    for _ in range(10):
        h.joints(0.08)
    h.phase = 'GRIP'
    h.hand_cmd(True)
    for w in (0.06, 0.04, 0.032, 0.031, 0.031, 0.031, 0.031, 0.031, 0.031):   # stops on a 3 cm object
        h.joints(w)
    h.hand_step()
    assert h.hand_holds(h.t) is True and h.beliefs[-1] == (0, 1) and h.fingers[-1] is False
    h2 = Hand()
    for _ in range(10):
        h2.joints(0.08)
    h2.phase = 'GRIP'
    h2.hand_cmd(True)
    for w in (0.05, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0):                        # closed on nothing
        h2.joints(w)
    h2.hand_step()
    assert h2.hand_holds(h2.t) is False and h2.beliefs[-1] == (0, 0)
    assert h2.cmds[-1] is True                                                   # not reopened during GRIP ...
    h2.phase = 'HOME'
    h2.hand_step()
    assert h2.cmds[-1] is False                                                  # ... but at home: ready again by itself


def test_give_opens_when_the_hand_holds_the_object():
    h = Hand()
    h.hand_closed_cmd, h.hand_width, h.hand_width_t = True, 0.03, h.t
    h.phase, h.p_t, h.palm_raw, h.is_still = 'PRESENT', np.zeros(3), np.array([0.0, 0.0, 0.08]), True
    for _ in range(30):                     # 1 s at 30 Hz
        h.t += 1.0 / 30.0
        h.hand_width_t = h.t
        h.hand_step()
    assert h.cmds and h.cmds[-1] is False


def test_follower_ik_null_space_keeps_the_tcp():
    import pinocchio as pin
    m = pin.buildModelFromXML(urdf_xml())
    d, fid = m.createData(), m.getFrameId(tcp_frame())
    idx = [m.joints[m.getJointId(n)].idx_q for n in joint_names()]
    assert len(idx) == 7

    def fkj(q):
        x = pin.neutral(m); x[idx] = q
        pin.framesForwardKinematics(m, d, x)
        return d.oMf[fid].homogeneous.copy(), pin.computeFrameJacobian(m, d, x, fid, pin.LOCAL_WORLD_ALIGNED)[:, idx]
    q = np.array([-0.0101, -0.6979, 0.0071, -2.3598, 0.0022, 1.5687, 0.6939])
    q_rest = q + np.array([0.3, 0.0, -0.3, 0.0, 0.0, 0.0, 0.0])    # a rest posture with a different elbow
    F0, J = fkj(q)
    Jp = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), np.eye(6))
    q1 = q + (np.eye(7) - Jp @ J) @ (0.2 * (q_rest - q))
    F1, _ = fkj(q1)
    assert np.linalg.norm(q1 - q) > 1e-3                              # the elbow moved ...
    assert np.linalg.norm(F1[:3, 3] - F0[:3, 3]) < 2e-3                # ... the TCP did not (first order)


def test_ik_step_seven_joints():
    from franka_thales_experiments.nodes.ruckig_follower import ik_step
    J = np.random.default_rng(0).normal(size=(6, 7))
    q, lo, hi = np.zeros(7), -np.ones(7), np.ones(7)
    err = np.r_[0.01, 0.0, 0.0, 0.0, 0.0, 0.0]
    q1 = ik_step(J, err, np.ones(6), q, lo, hi)
    assert q1.shape == (7,) and np.allclose(J @ (q1 - q), err, atol=1e-3)


def test_unavailable_or_rejected_close_does_not_report_a_grasp():
    from concurrent.futures import Future
    from std_srvs.srv import SetBool
    h = Hand()
    h.joints(0.08)
    h.hand_cli.service_is_ready = lambda: False
    assert not h.hand_cmd(True) and not h.hand_closed_cmd
    h.hand_cli.service_is_ready = lambda: True
    future = Future()
    h.hand_cli.call_async = lambda request: future
    h.hand_cmd(True)
    h.joints(0.08, 0.3)
    assert h.hand_holds(h.t) is None
    future.set_result(SetBool.Response(success=False))
    assert not h.hand_closed_cmd and h.hand_holds(h.t) is False


def test_stale_joint_feedback_never_rearms_the_hand():
    h = Hand()
    h.joints(0.08)
    h.t += 0.6
    h.hand_step()
    assert not h.fingers and not h.hand_settled(h.t)


def test_dispatched_close_without_motion_does_not_confirm_a_grasp():
    h = Hand()
    h.joints(0.08)
    assert h.hand_cmd(True)
    h.joints(0.08, 0.3)
    assert h.hand_holds(h.t) is None
    h.joints(0.042)
    h.joints(0.042, 0.3)
    assert h.hand_holds(h.t) is True


def test_d405_collision_is_on_the_calibrated_side_of_the_hand(monkeypatch):
    from pathlib import Path
    import yaml
    from scipy.spatial.transform import Rotation
    root = Path(__file__).resolve().parents[1]
    monkeypatch.syspath_prepend(str(root / 'scripts'))
    import grasp_pose_base as base
    e = yaml.safe_load((root / 'config/d405_extrinsics.yaml').read_text())
    rotation = Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix()
    bounds = base.d405_bounds(rotation, np.array([e['translation'][k] for k in 'xyz']))
    points = np.array([[0.059, -0.002, -0.053], [0.06, 0., -0.05]])
    axes = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]])[None]
    assert base.camera_hits(points, np.zeros((1, 3)), axes, np.zeros(1), 1., bounds)[0]
    assert not base.camera_hits(points, np.zeros((1, 3)), axes, np.zeros(1), -1., bounds)[0]


def test_close_window_excludes_old_motion_and_detects_new_drift():
    from collections import deque
    h = Hand()
    h.hand_window = deque()
    h.joints(0.08)
    h.hand_cmd(True)
    h.joints(0.0554)
    h.joints(0.055)
    for _ in range(5):
        h.joints(0.055)
    h.joints(0.05485)
    assert h.hand_holds(h.t) is True  # only 0.15 mm in the last 0.2 s
    for i in range(1, 7):
        h.joints(0.05485 - i * 0.00015)
    assert h.hand_holds(h.t) is None  # continuous 3 mm/s closure
    h.joints(0.054, 0.6)
    assert h.hand_holds(h.t) is None  # missing feedback cannot count as settling


def _closing_hand():
    h = Hand()
    h.phase, h.gripper_active = 'GRIP', True
    h.p_t, h.palm, h.palm_v = np.zeros(3), np.zeros(3), np.zeros(3)
    h.abort_speed, h.abort_move = 0.3, 0.05
    h.hand_grip_s, h.hand_lift_after_s, h.lift_m = 1.5, 0.4, 0.1
    h.set_phase = lambda phase: setattr(h, 'phase', phase)
    h.joints(0.08)
    h.hand_cmd(True)
    h.descend = dict(grip_t=h.t, t=h.t, palm=h.palm.copy(), g=h.p_t.copy(), R=np.eye(3))
    return h


def test_empty_franka_hand_does_not_trigger_a_passive_latch_during_lift():
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    from franka_thales_experiments.follow.targets import TargetMixin
    h = _closing_hand()
    h.joints(0.001)
    h.joints(0.001, 0.25)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert h.phase == 'LIFT' and not h.last_fired
    h.home, h.enabled = (np.zeros(3), np.eye(3)), True
    h.give_on, h.give_after_grasp = False, False
    h.d405_hits, h.d405_confirm_n = [], 2
    h.evidence, h.ev_confirm = 0., 1.
    h.gripper_open = lambda now: False
    TargetMixin._goal(h, h.t)
    assert not h.last_fired
    h.gripper_active = False
    TargetMixin._goal(h, h.t)
    assert h.last_fired


def test_wrist_force_interrupts_closure_without_identifying_the_contact():
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    h = _closing_hand()
    h.grip_pinch_n = 25.
    h.f_ext, h.f_ext_t = np.array([0., 0., 28.]), h.t
    h.abort_grasp = lambda reason: reason
    reason = GraspCycleMixin.grasp_goal(h, h.t)
    assert h.cmds == [True, False]
    assert reason == 'external force during closing (28 N)'


def test_lift_dwell_restarts_if_fingers_move_again():
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    h = _closing_hand()
    h.joints(0.054)
    h.joints(0.054, 0.25)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert h.phase == 'GRIP'
    h.joints(0.051, 0.25)
    GraspCycleMixin.grasp_goal(h, h.t)
    h.joints(0.051, 0.25)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert h.phase == 'GRIP'  # Only the second stable interval counts.
    h.joints(0.051, 0.41)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert h.phase == 'LIFT'


def test_sliding_object_cannot_lift_on_individually_stable_windows():
    from collections import deque
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    h = _closing_hand()
    h.hand_window = deque()
    for i in range(16):
        # 0.3 mm per 0.2 s, but 0.6 mm over the pre-lift dwell.
        w = 0.054 - i * 0.000075
        h.joints(w)
        GraspCycleMixin.grasp_goal(h, h.t)
        assert h.phase == 'GRIP'
    for _ in range(12):
        h.joints(w)
        GraspCycleMixin.grasp_goal(h, h.t)
        if h.phase == 'LIFT':
            break
    assert h.phase == 'LIFT'


def test_committed_camera_side_and_width_belong_to_the_accepted_pose():
    from types import SimpleNamespace
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    from franka_thales_experiments.utils.grasp_commit import GraspCommit
    h = Hand()
    h.gc = GraspCommit(n_commit=1, n_switch=3, abs_pad=True)
    h.gc_on, h.phase, h.palm_raw, h.held_max = True, 'CONFIRM', np.zeros(3), 0.3
    h.palm = None

    def send(z, w, width, both):
        pose = SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.06),
                               orientation=SimpleNamespace(x=0., y=0., z=z, w=w))
        h.t += 0.03
        GraspCycleMixin.on_grasp(h, SimpleNamespace(pose=pose, width=width, gripper_camera=both, score=0.8))

    send(0., 1., 0.04, True)
    send(1., 0., 0.04, False)  # Only the flipped heading keeps the D405 clear.
    assert h.grasp_cam_locked and np.allclose(h.grasp[1], np.diag([-1., -1., 1.]))
    send(0.6, 0.8, 0.08, True)  # Not enough evidence to switch.
    assert h.grasp_cam_locked and h.grasp_width == 0.04
    h.phase = 'GRIP'
    send(0., 1., 0.07, True)
    assert h.grasp_width == 0.04


def test_last_centimetres_respect_camera_lock():
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    h = Hand()
    h.R_t = np.eye(3)
    flipped = np.diag([-1., -1., 1.])
    h.grasp_cam_locked = False
    assert np.isclose(GraspCycleMixin.wrist_turn(h, flipped), 0.)
    h.grasp_cam_locked = True
    assert np.isclose(GraspCycleMixin.wrist_turn(h, flipped), np.pi)


def test_contact_aborts_before_waiting_for_wrist_or_lateral_alignment():
    from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
    h = Hand()
    h.phase, h.gripper_active = 'DESCEND', True
    h.palm, h.palm_v = np.zeros(3), np.zeros(3)
    h.abort_speed, h.abort_move = 0.3, 0.05
    h.hand_fresh = lambda now: True
    h.gripper_open = lambda now: True
    h.object_state = lambda now: (1.,)
    h.descend_v, h.descend_wait_m, h.grasp_align_deg = 0.06, 0.03, 10.
    h.descend_force, h.lateral_tol = 20., 0.012
    h.f_ext, h.f_ext_t = np.array([0., 0., 25.]), h.t
    h.abort_grasp = lambda reason: reason
    h.q = np.zeros(7)
    h.fk = lambda q: np.eye(4)
    for turn in (0., 0.5):
        h.wrist_turn = lambda R: turn
        h.descend = dict(t=h.t, palm=h.palm.copy(), R=np.eye(3), axis=np.array([0., 0., 1.]),
                         h0=0.075, s=0.05, g=np.array([0.013, 0., 0.]))
        assert GraspCycleMixin.grasp_goal(h, h.t) == 'contact during alignment'
        assert not h.cmds


def test_stop_before_first_joint_message_holds_first_measured_pose():
    from types import SimpleNamespace
    from franka_thales_experiments.nodes.handover_manager import HandoverManager
    from franka_thales_experiments.follow.targets import TargetMixin
    h = Hand()
    h.enabled, h.R_t = True, None
    h.set_phase = lambda phase, why: setattr(h, 'phase', phase)
    HandoverManager.on_command(h, SimpleNamespace(data='stop'))
    assert h.phase == 'STOP' and not h.enabled
    h.p_t, h.R_t = np.array([0.45, 0., 0.6]), np.eye(3)
    h.home = (np.array([0.6, 0., 0.4]), np.eye(3))
    p, R = TargetMixin._goal(h, h.t)
    assert np.array_equal(p, h.p_t) and np.array_equal(R, h.R_t)
    assert not np.shares_memory(p, h.p_t)
