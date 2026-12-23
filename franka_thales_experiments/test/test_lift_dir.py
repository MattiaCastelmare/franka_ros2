"""22/12/2026: grasp_cycle.lift_dir, the lift away from the giver's thumb (off by default = straight up)."""
import numpy as np
from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin


class _B(GraspCycleMixin):
    def __init__(self, a=0.0, b=0.0, zmin=0.5):
        self.lift_back, self.lift_palm, self.lift_min_up = a, b, zmin
        self.p_t = np.array([0.5, 0.0, 0.3])


def test_off_is_straight_up():
    d = dict(axis=np.array([1.0, 0.0, 0.0]), palm=np.array([0.6, 0.0, 0.25]))
    assert np.allclose(_B().lift_dir(d), [0, 0, 1])


def test_side_grasp_backs_out_and_stays_up():
    d = dict(axis=np.array([1.0, 0.0, 0.0]), palm=None)   # approached along +x
    v = _B(a=0.5).lift_dir(d)
    assert abs(np.linalg.norm(v) - 1) < 1e-9 and v[0] < -0.3 and v[2] >= 0.5 - 1e-9


def test_away_from_palm_horizontally():
    d = dict(axis=np.array([0.0, 0.0, -1.0]), palm=np.array([0.5, 0.1, 0.25]))   # palm on +y of the gripper
    v = _B(b=0.4).lift_dir(d)
    assert v[1] < -0.2 and v[2] > 0.5


def test_never_downwards():
    d = dict(axis=np.array([0.0, 0.0, 1.0]), palm=None)   # an approach from below: backing out would go down
    v = _B(a=1.0).lift_dir(d)
    assert v[2] >= 0.5 - 1e-9


def test_away_from_the_palm_only_when_it_is_to_the_side():
    down = np.array([0.0, 0.0, -1.0])
    b = _B(b=0.5)
    b.lift_palm_min = 0.08
    v = b.lift_dir(dict(axis=down, palm=np.array([0.5, 0.11, 0.28])))    # the pen in the fingers: the palm 11 cm to the side
    assert v[1] < -0.6 and v[2] > 0.6
    v = b.lift_dir(dict(axis=down, palm=np.array([0.5, 0.05, 0.25])))    # an object on the palm: straight up
    assert np.allclose(v, [0, 0, 1])
