"""What the voice says about the gripper (1/12 lab, lab_voice_20261201_105250)."""
import numpy as np

from franka_thales_experiments.utils.voice_parsing import GripperAnnouncer


def run(gripper_at, phase_at, dist_at, t_end, dt=0.25):
    a, said, t = GripperAnnouncer(), [], -2.0
    while t <= t_end:
        a.hand(t, dist_at(t))
        s = a.update(t, gripper_at(t), phase_at(t))
        if s:
            said.append((round(t, 2), s))
        t += dt
    return said


def step(points):
    """piecewise constant: [(t0, v0), (t1, v1), ...]"""
    return lambda t: [v for t0, v in points if t >= t0][-1]


def test_the_lab_case_says_at_most_a_corrected_ready():
    # 1/12: stop during PRESENT at 0, the person takes the object, the hand at the pads, the estimator flickering
    gripper = step([(-9, 'closed_object'), (0.44, 'closed_empty'), (2.11, 'closed_object'), (4.30, 'closed_empty'),
                    (6.11, 'armed'), (9.83, 'closed_empty')])
    phase = step([(-9, 'PRESENT'), (0.0, 'STOP')])
    d = dict(zip(np.arange(-1.0, 11.0, 0.5).round(1), [.13, .31, .52, .56, .43, .38, .40, .28, .36, .51, .52, .54, .53, .21, .21,
                                                        .22, .22, .34, .53, .67, .79, None, .25, None]))
    dist = lambda t: d.get(round(np.floor(t * 2) / 2, 1), 0.6)
    said = [s for _, s in run(gripper, phase, dist, 14.0)]
    assert said in ([], ['Gripper ready.', 'Sorry, the gripper is still closed.'])   # no drop, no 'I have the object'


def test_a_real_drop_is_said():
    said = run(step([(-9, 'closed_object'), (5.0, 'closed_empty')]), lambda t: 'HOME', lambda t: 0.8, 10.0)
    assert [s for _, s in said] == ['I dropped it. Rearm the gripper.'] and 5.9 <= said[0][0] <= 6.6


def test_a_real_rearm_is_said_once_the_hand_is_away():
    # the person opens the fingers by hand (at the pads until 3 s), armed from 2 s
    said = run(step([(-9, 'closed_empty'), (2.0, 'armed')]), lambda t: 'STOP', lambda t: 0.1 if t < 3.0 else 0.7, 10.0)
    assert [s for _, s in said] == ['Gripper ready.'] and 3.5 <= said[0][0] <= 4.1


def test_a_short_flicker_says_nothing():
    said = run(step([(-9, 'armed'), (3.0, 'closed_empty'), (4.0, 'armed')]), lambda t: 'HOME', lambda t: 0.8, 10.0)
    assert said == []


def test_a_drop_long_after_a_flicker_during_a_give_is_said():
    gripper = step([(-9, 'closed_object'), (1.0, 'closed_empty'), (1.5, 'closed_object'), (20.0, 'closed_empty')])
    phase = step([(-9, 'PRESENT'), (3.0, 'HOME')])
    said = run(gripper, phase, lambda t: 0.8, 25.0)
    assert [s for _, s in said] == ['I dropped it. Rearm the gripper.']


def test_empty_to_object_after_a_give_says_nothing():
    # 1/12 11:05: given at 0, the estimator says 'object' again 3 s later (the hand rearming the fingers), then armed
    gripper = step([(-9, 'closed_object'), (1.0, 'closed_empty'), (4.0, 'closed_object'), (8.0, 'armed')])
    phase = step([(-9, 'PRESENT'), (0.0, 'RELEASED'), (1.0, 'RETURN'), (2.0, 'HOME')])
    said = run(gripper, phase, lambda t: 0.8, 15.0)
    assert [s for _, s in said] == ['Gripper ready.']
