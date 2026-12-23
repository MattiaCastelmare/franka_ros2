"""23/12/2026: hand_soft_free_m: a finger on the object: first up, then aside, then down again (grasp_cycle.slide_free)."""
import numpy as np
import pytest

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
from test_soft_stop import descending


def start(free=0.012, side=1.0, palm=(0.0, 0.0, -0.3)):
    h, _ = descending(0.0, 0.0)
    h.soft_free, h.palm = free, np.array(palm)
    h.slide_free = lambda *a: GraspCycleMixin.slide_free(h, *a)
    d = h.descend
    d.update(s=0.09, R=np.diag([1.0, -1.0, -1.0]))   # approach down, closing along -y
    h.force = lambda f: (setattr(h, 'f_ext', np.array([0.0, 0.0, f])), setattr(h, 'f_ext_t', h.t),
                         setattr(h, 'tau_ext', np.array([-side * 0.04 * f, 0.0, 0.0])))
    return h, d


def step(h, d, f, dt=0.02):
    h.t += dt
    h.force(f)
    return GraspCycleMixin.slide_free(h, d, h.t, dt, np.zeros(3), h.f_ext, f)


@pytest.mark.parametrize('side', [1.0, -1.0])
def test_up_then_aside_towards_the_finger_then_free(side):
    h, d = start(side=side)
    assert step(h, d, 20.0) is None and d['soft_hold']
    real = 0.06                                                   # the TCP is 4 cm over the grasp, the target was 1 cm over it
    assert d['s'] == pytest.approx(real, abs=1e-3) and d['free']['s'] == pytest.approx(real - 0.012, abs=1e-3)
    step(h, d, 20.0)
    assert np.allclose(d.get('soft_off', 0.0), 0.0)               # nothing sideways while still down
    d['s'] = d['free']['s']
    for _ in range(40):
        assert step(h, d, 0.0) is None
        if not d.get('free'):
            break
    assert not d['free'] and not d['soft_hold']
    assert abs(d['soft_off'][1]) == pytest.approx(0.02, abs=1e-3) and np.sign(d['soft_off'][1]) == np.sign(h_side(side))


def h_side(side):
    """The finger's side: closing axis y of R = -y world, torque about x of R = +x world -> cy = side * 4 cm along -y."""
    return -side


def test_never_towards_the_giver_and_at_most_twice():
    h, d = start(palm=(0.0, -0.10, 0.0))
    assert 'no way aside' in step(h, d, 20.0)
    h, d = start()
    d['free_n'] = 2
    assert 'no way aside' in step(h, d, 20.0)


def test_still_touching_is_given_up_and_no_touch_changes_nothing():
    h, d = start()
    out = None
    for _ in range(60):
        out = step(h, d, 20.0)
        if out:
            break
    assert 'again' in out
    h, d = start()
    assert step(h, d, 2.0) is None and not d.get('free') and not d['soft_hold'] and d['s'] == 0.09


def test_the_whole_goal_goes_up_and_off_is_as_before():
    h, d = start()
    h.force(20.0)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert d['free'] and d['s'] < 0.07
    h, d = start(free=0.0)
    h.force(8.0)
    GraspCycleMixin.grasp_goal(h, h.t)
    assert not d.get('free') and d['s'] == pytest.approx(0.09, abs=0.002)
