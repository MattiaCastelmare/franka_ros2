"""11/12/2026: the grasp heading kept (grasp_heading_sticky_s): of a grasp's two symmetric headings the one chosen last stays, no
180 deg flip-flop of the wrist (lockstep twin L40, the watch: joint 7 10 reversals, 11.4 rad, no descent in 25 s)."""
import numpy as np

from franka_thales_experiments.follow.targets import TargetMixin

F = np.diag([-1.0, -1.0, 1.0])


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ np.diag([1.0, -1.0, -1.0])   # tool down


class Brain(TargetMixin):
    def __init__(self, sticky):
        self.heading_sticky_s, self.q7_max, self.cam_xy, self.palm, self.t = sticky, 0.0, None, None, 0.0
        self.grasp_cam_locked = False

    def now(self):
        return self.t


def flipped(A, B):
    return np.trace(A.T @ B) < 0.0


def test_second_view_only_while_waiting_for_a_first_grasp():
    from types import SimpleNamespace
    h = Brain(1.)
    h.phase, h.phase_t = 'FOLLOW', 10.
    h.grasp_view_back, h.view_rate, h.view_m, h.search_quiet_s = 0.065, 0.06, 0.20, 5.
    h.palm, h.grasp = np.array([0.6, 0., 0.5]), None
    h.gc_on, h.grasp_on = True, True
    h.gc = SimpleNamespace(current=lambda *a: None, t_commit=None)
    h.palm_raw, h.hand_fresh = None, lambda t: True
    h.decision_velocity = lambda: None
    p = h.palm + [0., 0., 0.20]
    h.view_goal = lambda: (p, rz(0.))
    assert np.allclose(h.follow_goal(15.)[0], p)
    assert np.allclose(h.follow_goal(15.5)[0], [0.57, 0., 0.70])
    back, R = h.follow_goal(18.)
    assert np.allclose(back, [0.535, 0., 0.70])
    assert np.allclose(back + np.linalg.norm(h.palm - back) * R[:, 2], h.palm)
    assert np.allclose(p, [0.6, 0., 0.7])
    h.hand_fresh = lambda t: False
    assert np.allclose(h.follow_goal(18.)[0], p)
    h.hand_fresh = lambda t: True
    h.grasp = (p, rz(0.), 17.)
    assert np.allclose(h.follow_goal(18.)[0], p)


def test_off_follows_the_nearer_heading_each_time():
    b = Brain(0.0)
    R = rz(0.0)
    first = b.camera_away(rz(np.radians(80.0)), R, np.zeros(3))
    second = b.camera_away(rz(np.radians(100.0)), R, np.zeros(3))   # the reference went past 90 deg: the other heading
    assert flipped(first, second)


def test_sticky_keeps_the_heading_chosen_last():
    b = Brain(1.0)
    R = rz(0.0)
    first = b.camera_away(rz(np.radians(80.0)), R, np.zeros(3))
    b.t = 0.5
    second = b.camera_away(rz(np.radians(100.0)), R, np.zeros(3))
    assert not flipped(first, second)
    b.t = 2.0   # not refreshed within heading_sticky_s: chosen again
    third = b.camera_away(rz(np.radians(100.0)), R, np.zeros(3))
    assert flipped(first, third)


def test_standoff_compensates_for_open_fingers_during_a_turn():
    from scipy.spatial.transform import Rotation
    b = Brain(0.)
    b.pregrasp_m = 0.075
    b.q = np.zeros(7)
    b.phase = 'FOLLOW'
    p, R = np.array([0.55, -0.2, 0.56]), rz(0.)
    T = np.eye(4)
    T[:3, :3] = R @ Rotation.from_euler('x', 30., degrees=True).as_matrix()
    b.fk = lambda q: T
    nominal = p - 0.075 * R[:, 2]
    assert np.allclose(b.standoff_point(p, R), nominal)
    b.turn_clearance = True
    target = b.standoff_point(p, R)
    assert target[2] > nominal[2] + 0.025
    assert np.allclose(target[:2], nominal[:2])
    T[:3, :3] = R
    assert np.allclose(b.standoff_point(p, R), nominal)
    T[:3, :3] = R @ np.diag([-1., -1., 1.])
    assert np.allclose(b.standoff_point(p, R), nominal)


def test_q7_estimate_wraps_the_yaw_derivative_at_pi():
    b = Brain(0.)
    b.q = np.zeros(7)
    b.q[6] = 2.4
    start = np.pi - 0.02

    def fk(q):
        T = np.eye(4)
        T[:3, :3] = rz(start + q[6] - b.q[6])
        return T

    b.fk = fk
    assert np.isclose(b.q7_after(rz(start + 0.2)), 2.6)


def test_camera_side_uses_the_measured_lens_height_when_enabled():
    b = Brain(0.)
    b.cam_xy = np.array([0.059, -0.011])
    b.cam = (np.array([0.059, -0.011, -0.042]), np.array([0., 0., 1.]))
    b.palm = np.array([0.56, 0.011, 0.5])
    p, R = np.array([0.5, 0., 0.55]), rz(0.)
    assert flipped(b.camera_away(R, R, p), R)
    b.camera_3d = True
    assert np.allclose(b.camera_away(R, R, p), R)
    b.palm[2] += 0.035
    assert flipped(b.camera_away(R, R, p), R)
    b.grasp_cam_locked = True
    assert np.allclose(b.camera_away(R, R, p), R)


def test_search_limit_stays_on_first_confirmation_across_retries():
    h = Brain(1.)
    h.phase, h.grasp_on, h.grasp_search_start = 'FOLLOW', True, 10.
    assert not h.grasp_search_expired(24.)
    h.grasp_search_limit = 5.
    assert not h.grasp_search_expired(14.99)
    for h.phase in ('DESCEND', 'GRIP', 'LIFT', 'RETURN', 'CONFIRM'):
        assert not h.grasp_search_expired(16.)
    h.phase, h.phase_t = 'FOLLOW', 15.
    assert h.grasp_search_expired(15.)
    view = (np.array([.5, 0., .7]), rz(0.))
    h.view_goal = lambda: view
    p, R = h.follow_goal(15.)
    np.testing.assert_array_equal(p, view[0])
    np.testing.assert_array_equal(R, view[1])
    h.grasp_search_start = 18.
    assert not h.grasp_search_expired(18.)
