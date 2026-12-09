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
            def service_is_ready(s): return False
        self.hand_cli = Cli()

    def now(self): return self.t
    def get_logger(self): return _Log()
    def on_fingers(self, m): self.fingers.append(m.data)
    def on_belief(self, m): self.beliefs.append((int(m.data[0]), int(m.data[1])))

    def hand_cmd(self, close, why=''):
        self.cmds.append(bool(close))
        FrankaHandMixin.hand_cmd(self, close, why)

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
