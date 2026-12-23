"""22/12/2026: hand_soft_stop_n: a contact on the way down is not pressed (cards on the palm: 7 N grew to 172 N in the 1 s hold)."""
import numpy as np
import pytest

from franka_thales_experiments.follow.grasp_cycle import GraspCycleMixin
from test_franka_fr3 import _closing_hand


def descending(force, stop):
    h = _closing_hand()
    h.phase, h.q = 'DESCEND', np.zeros(7)
    h.soft_n, h.soft_v, h.soft_max, h.soft_hold_s, h.soft_up, h.soft_first, h.soft_stop_n = 6.0, 0.06, 0.02, 1.0, 0.02, True, stop
    h.descend_force = 0.0
    h.descend_wait_m, h.descend_v, h.grasp_align_deg = 0.0, 0.05, 180.0
    h.wrist_turn = lambda R: 0.0
    h.fk = lambda q: np.block([[np.eye(3), np.array([[0.0], [0.0], [0.04]])], [np.zeros((1, 3)), 1.0]])   # the TCP 4 cm over the grasp
    h.hand_fresh, h.object_state = (lambda now: True), (lambda now: (1.0,))
    h.gripper_open, h.abort_grasp = (lambda now: True), (lambda why: ('abort', why))
    h.f_ext, h.f_ext_t, h.tau_ext = np.array([0.0, 0.0, force]), h.t, None
    h.descend.update(axis=np.array([0.0, 0.0, -1.0]), h0=0.10, s=0.09)   # the target only 1 cm over it
    return h, GraspCycleMixin.grasp_goal(h, h.t)


def test_over_the_stop_force_up_at_once():
    assert descending(30.0, 15.0)[1][0] == 'abort'


@pytest.mark.parametrize('stop, s', [(0.0, 0.09), (15.0, 0.06)])
def test_target_back_to_the_real_tcp(stop, s):
    assert descending(8.0, stop)[0].descend['s'] == pytest.approx(s, abs=0.002)
