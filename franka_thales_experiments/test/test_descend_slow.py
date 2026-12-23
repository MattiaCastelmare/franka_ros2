"""23/12/2026: grasp_descend_slow_m: the last stretch of the descent at a fixed low speed (grasp_cycle.grasp_goal)."""
import numpy as np
import pytest

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
from test_soft_stop import descending


def profile(slow, v=0.04, dt=0.02, h0=0.10):
    h, _ = descending(0.0, 0.0)
    h.descend_time, h.descend_slow, h.descend_slow_v = 1.45, slow, v
    h.descend.update(s=0.0, tau=0.0, h0=h0)
    h.touching = lambda now: False
    h.hand_close_tol, h.hand_close_dwell, h.hand_close_timeout, h.hand_arrival_extra = 0.01, 99.0, 99.0, 0.0
    S = [0.0]
    for _ in range(300):
        h.t += dt
        GraspCycleMixin.grasp_goal(h, h.t)
        S.append(h.descend['s'])
        if S[-1] >= h0 - 1e-6:
            break
    S = np.array(S)
    return S, np.diff(S) / dt


def test_off_is_the_profile_of_before():
    S, V = profile(0.0)
    assert V.max() == pytest.approx(1.875 * 0.10 / 1.45, rel=0.05) and len(V) * 0.02 == pytest.approx(1.46, abs=0.06)


def test_last_stretch_slow_no_jump_and_it_arrives():
    S, V = profile(0.05)
    assert V[S[:-1] >= 0.05].max() <= 0.04 + 1e-6 and V[S[:-1] < 0.04].max() > 0.07
    assert np.diff(V).min() > -0.06                                # braking, no dead stop
    assert S[-1] == pytest.approx(0.10, abs=1e-6) and 1.7 < len(V) * 0.02 < 2.6
