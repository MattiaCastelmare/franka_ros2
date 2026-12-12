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
