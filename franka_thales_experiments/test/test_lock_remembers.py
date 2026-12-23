"""23/12/2026: a heading locked by the wrist camera is kept by the next grasps without a lock (targets.camera_away)."""
import numpy as np
import pytest

from franka_thales_experiments.follow.targets import TargetMixin

F = np.diag([-1.0, -1.0, 1.0])


class Brain:
    camera_away = TargetMixin.camera_away

    def __init__(self, remembers):
        self.lock_remembers, self.heading_rare, self.heading_sticky_s, self.q7_max = remembers, True, 3.0, 0.0
        self.R_t, self.palm, self.t, self.grasp_cam_locked = np.eye(3), None, 0.0, False
        self.camera_offset = lambda: None

    def now(self):
        self.t += 0.05
        return self.t


@pytest.mark.parametrize('remembers', [False, True])
def test_after_a_locked_grasp(remembers):
    b, R = Brain(remembers), np.eye(3)
    assert np.allclose(b.camera_away(R, R, None), R)
    b.grasp_cam_locked = True
    assert np.allclose(b.camera_away(R, R @ F, None), R @ F)
    b.grasp_cam_locked = False
    assert np.allclose(b.camera_away(R, R, None), R @ F if remembers else R)
