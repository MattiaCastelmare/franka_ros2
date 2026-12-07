"""resume_at_checkpoint: start_recovery of the pick-and-place trajectory (utils.pick_place_task).

Pure numpy. Ported with the feature from franka_ros2 (franka_experiments/test/test_pick_place_task.py).
"""

import numpy as np
import pytest

from franka_experiments.utils.pick_place_task import PickPlaceTrajectory

def _trajectory():
    # The values of config/pick_place.yaml
    return PickPlaceTrajectory(
        home=np.array([0.3, 0.0, 0.5]), lateral_offset=0.24, down_offset=0.20, drop_offset=0.06,
        move_time=2.5, drop_time=0.8, transfer_time=2.5, return_time=2.5,
        wait_pick=0.8, wait_drop=0.8, wait_transfer=0.8, wait_home=0.8,
    )



def _task(traj, t):
    """The task's own position at trajectory time t (no recovery)."""
    return traj._task_at(t)[0].copy()


def test_recovery_rejoins_the_transfer_at_the_point_closest_to_the_ee():
    """Stopped mid transfer (7.75) with the EE pushed 10 cm off the path ahead of it (8.4)."""
    traj = _trajectory()
    p_from = _task(traj, 8.4) + np.array([0.10, 0.0, 0.0])
    rec = traj.start_recovery(7.75, p_from)
    assert rec.name == 'RECOVER_TO_PLACE' and rec.t_join == pytest.approx(8.4, abs=0.02)
    assert rec.window == pytest.approx((7.75, 9.0))
    assert rec.duration == pytest.approx(max(1.0, 1.875 * np.linalg.norm(rec.offset) / 0.2))


def test_the_merge_starts_at_the_ee_and_ends_on_the_path_never_cutting_across():
    """The reference is the task from t_join plus an offset that only shrinks: it runs alongside
    the path, as the task goes on, and lands on it with the path's own velocity."""
    traj = _trajectory()
    p_from = _task(traj, 8.4) + np.array([0.10, 0.0, 0.05])
    rec = traj.start_recovery(7.75, p_from)
    p, v, _, phase, _ = traj.reference(7.75, 1.0, 0.0)
    assert phase == 'RECOVER_TO_PLACE' and np.allclose(p, p_from)
    assert np.allclose(v, traj._task_at(rec.t_join)[1])     # the path's own velocity, no stop
    gaps = []
    for u in np.linspace(0.0, 1.0, 21):
        s = 7.75 + u * rec.duration
        gaps.append(np.linalg.norm(traj.reference(s, 1.0, 0.0)[0] - _task(traj, rec.t_join + s - 7.75)))
    assert np.all(np.diff(gaps) <= 1e-12) and gaps[-1] < 1e-9
    s_end = 7.75 + rec.duration + 1e-6
    p, v, _, phase, _ = traj.reference(s_end, 1.0, 0.0)
    assert phase != 'RECOVER_TO_PLACE' and np.allclose(p, _task(traj, rec.t_join + rec.duration), atol=1e-6)


def test_recovery_never_goes_back_along_a_transit():
    """Pushed back toward pick, mid transfer: it rejoins where it stopped, not behind it."""
    traj = _trajectory()
    rec = traj.start_recovery(7.75, _task(traj, 7.0) + np.array([0.05, 0.0, 0.0]))
    assert rec.t_join == pytest.approx(7.75)


def test_recovery_inside_an_ascent_climbs_to_the_top_and_redoes_the_descent():
    """descent_from_top: a straight move up to the top while the task waits there, then the descent."""
    traj = PickPlaceTrajectory(
        home=np.array([0.3, 0.0, 0.5]), lateral_offset=0.24, down_offset=0.20, drop_offset=0.06,
        move_time=2.5, drop_time=0.8, transfer_time=2.5, return_time=2.5,
        wait_pick=0.8, wait_drop=0.8, wait_transfer=0.8, wait_home=0.8, descent_from_top=True,
    )
    p_from = traj.pick_down + np.array([0.0, 0.05, 0.02])
    rec = traj.start_recovery(5.3, p_from)
    assert rec.name == 'RECOVER_TO_PICK' and rec.hold and rec.t_join == pytest.approx(3.3)
    assert rec.duration == pytest.approx(max(1.0, 1.875 * np.linalg.norm(traj.pick - p_from) / 0.2))
    for u in (0.0, 0.3, 0.7, 1.0):
        p, v, _, phase, _ = traj.reference(5.3 + u * rec.duration, 1.0, 0.0)
        along = np.dot(p - p_from, traj.pick - p_from) / np.dot(traj.pick - p_from, traj.pick - p_from)
        assert np.allclose(p, p_from + along * (traj.pick - p_from), atol=1e-9)     # on the straight line
    assert np.allclose(p, traj.pick) and np.allclose(v, 0.0)
    _, _, _, phase, _ = traj.reference(5.3 + rec.duration + 0.4, 1.0, 0.0)
    assert phase == 'SMALL_DESCENT_1'
    again = traj.start_recovery(5.3 + rec.duration / 2, p_from)
    assert again.hold and again.window == rec.window


def test_recovery_inside_an_ascent_rejoins_the_descent_and_redoes_it():
    traj = _trajectory()
    rec = traj.start_recovery(5.3, traj.pick_down + np.array([0.0, 0.05, 0.02]))
    assert rec.name == 'RECOVER_TO_PICK' and rec.window == pytest.approx((3.3, 4.1))
    assert 3.3 <= rec.t_join <= 4.1
    # Rejoined 2 cm above the bottom: the rest of the descent, the wait down there, the ascent
    assert np.allclose(_task(traj, rec.t_join)[:2], traj.pick_down[:2])
    assert _task(traj, rec.t_join)[2] == pytest.approx(traj.pick_down[2] + 0.02, abs=0.002)
    s_after = rec.s0 + rec.duration + 0.01
    assert traj.reference(s_after, 1.0, 0.0)[3] in ('WAIT_AT_DROP_1', 'SMALL_ASCENT_1')


def test_recovery_on_the_return_rejoins_before_home_or_skips_it():
    """Home a checkpoint: the search stops at home. Not: the next MOVE_TO_PICK is searched too."""
    with_home = _trajectory()
    p_from = _task(with_home, 16.3 + 1.25) + np.array([0.05, 0.0, 0.0])   # beside home -> pick
    rec = with_home.start_recovery(14.0, p_from)
    assert rec.name == 'RECOVER_TO_HOME' and 14.0 <= rec.t_join <= 15.5

    no_home = PickPlaceTrajectory(
        home=np.array([0.3, 0.0, 0.5]), lateral_offset=0.24, down_offset=0.20, drop_offset=0.06,
        move_time=2.5, drop_time=0.8, transfer_time=2.5, return_time=2.5,
        wait_pick=0.8, wait_drop=0.8, wait_transfer=0.8, wait_home=0.8, home_checkpoint=False,
    )
    rec = no_home.start_recovery(14.0, p_from)
    assert rec.name == 'RECOVER_TO_PICK' and rec.t_join == pytest.approx(16.3 + 1.25, abs=0.02)
    assert no_home.reference(rec.s0 + rec.duration + 0.01, 1.0, 0.0)[3:] == ('MOVE_TO_PICK', 1)


def test_recovery_interrupted_again_keeps_its_window():
    traj = _trajectory()
    first = traj.start_recovery(7.75, _task(traj, 8.4) + np.array([0.10, 0.0, 0.0]))
    p_again = np.array([0.5, 0.0, 0.3])
    again = traj.start_recovery(7.75 + first.duration / 2, p_again)
    assert again.window == first.window and again.name == first.name
    p, _, _, _, _ = traj.reference(again.s0, 1.0, 0.0)
    assert np.allclose(p, p_again)


def test_task_runs_on_after_a_recovery():
    traj = _trajectory()
    rec = traj.start_recovery(7.75, _task(traj, 8.4) + np.array([0.10, 0.0, 0.0]))
    s_end = rec.s0 + rec.duration
    t_end = rec.t_join + rec.duration       # trajectory time at the end of the merge
    for t, name in ((9.5, 'WAIT_AT_PLACE'), (10.0, 'SMALL_DESCENT_2'), (16.3 + 0.1, 'MOVE_TO_PICK')):
        assert traj.reference(s_end + t - t_end, 1.0, 0.0)[3] == name
    assert traj.reference(s_end + 16.4 - t_end, 1.0, 0.0)[4] == 1


def _raised(z=0.15):
    return PickPlaceTrajectory(
        home=np.array([0.3, 0.0, 0.5]), lateral_offset=0.24, down_offset=0.20, drop_offset=0.06,
        move_time=2.5, drop_time=0.8, transfer_time=2.5, return_time=2.5,
        wait_pick=0.8, wait_drop=0.8, wait_transfer=0.8, wait_home=0.8, z_offset=z, rise_time=2.5,
    )


def test_z_offset_rises_once_then_cycles_above_the_start():
    traj = _raised()
    start = np.array([0.3, 0.0, 0.5])
    assert np.allclose(traj.home, start + [0, 0, 0.15]) and np.allclose(traj.pick, traj.home + [0, -0.24, -0.20])
    p, v, _, phase, cycle = traj.reference(0.0, 1.0, 0.0)
    assert phase == 'RISE_TO_HOME' and np.allclose(p, start) and np.allclose(v, 0.0)
    p, _, _, phase, cycle = traj.reference(2.5, 1.0, 0.0)
    assert (phase, cycle) == ('MOVE_TO_PICK', 0) and np.allclose(p, traj.home)
    # The second cycle starts at the shifted home, no second rise
    _, _, _, phase, cycle = traj.reference(2.5 + traj.cycle_time + 0.1, 1.0, 0.0)
    assert (phase, cycle) == ('MOVE_TO_PICK', 1)
    assert traj.cycle_time == pytest.approx(16.3)


def test_z_offset_needs_a_rise_time_and_zero_changes_nothing():
    with pytest.raises(ValueError):
        PickPlaceTrajectory(home=np.zeros(3), lateral_offset=0.24, down_offset=0.2, drop_offset=0.06,
                            move_time=2.5, drop_time=0.8, transfer_time=2.5, return_time=2.5, wait_pick=0.8,
                            wait_drop=0.8, wait_transfer=0.8, wait_home=0.8, z_offset=0.1)
    flat, base = _raised(0.0), _trajectory()
    assert flat.prefix is None
    for s in (0.0, 3.0, 9.0):
        assert np.allclose(flat.reference(s, 1.0, 0.0)[0], base.reference(s, 1.0, 0.0)[0])


def test_recovery_on_the_way_up_rejoins_the_rise_then_starts_the_cycle():
    traj = _raised()
    rec = traj.start_recovery(1.2, _task(traj, 1.8) + np.array([0.05, 0.05, 0.0]))
    assert rec.name == 'RECOVER_TO_HOME' and rec.window == pytest.approx((1.2, 2.5))
    assert rec.t_join == pytest.approx(1.8, abs=0.02)
    _, _, _, phase, cycle = traj.reference(rec.s0 + rec.duration + 0.1, 1.0, 0.0)
    assert (phase, cycle) == ('MOVE_TO_PICK', 0)


def test_recovery_after_the_rise_uses_the_shifted_windows():
    traj = _raised()
    rec = traj.start_recovery(2.5 + 7.75, _task(traj, 2.5 + 8.4) + np.array([0.10, 0.0, 0.0]))
    assert rec.name == 'RECOVER_TO_PLACE' and rec.window == pytest.approx((2.5 + 7.75, 2.5 + 9.0))
    assert rec.t_join == pytest.approx(2.5 + 8.4, abs=0.02)
