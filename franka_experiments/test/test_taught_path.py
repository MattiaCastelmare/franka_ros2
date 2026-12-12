"""task:=taught: points marked in hand guiding, run as a cyclic task (utils/taught_path.py)."""

import math

import numpy as np
import pytest

from franka_experiments.utils import taught_path as tp

# three points in front of the FR3 (the TCP at q_home is about (0.31, 0, 0.49))
POINTS = np.array([[0.45, -0.15, 0.40], [0.45, 0.15, 0.40], [0.55, 0.0, 0.50]])


def test_file_round_trip_and_missing_file(tmp_path):
    path = str(tmp_path / 'sub' / 'taught.yaml')
    points, joints = tp.load(path)
    assert points.shape == (0, 3) and joints.shape == (0, 7)
    tp.save(path, POINTS, np.zeros((3, 7)))
    points, joints = tp.load(path)
    assert np.allclose(points, POINTS) and joints.shape == (3, 7)


def test_default_file_follows_the_ros_logs(monkeypatch):
    monkeypatch.delenv('KTE_TAUGHT_FILE', raising=False)
    monkeypatch.setenv('ROS_LOG_DIR', '/ws/experiment_logs/ros_log')
    assert tp.default_file() == '/ws/experiment_logs/taught_path.yaml'
    monkeypatch.setenv('KTE_TAUGHT_FILE', '/tmp/x.yaml')
    assert tp.default_file() == '/tmp/x.yaml'


def test_check_point():
    q = np.zeros(7)
    limits = (np.full(7, -1.0), np.full(7, 1.0))
    assert tp.check_point(POINTS[0], q, None, 0.28, 0.05, limits) is None
    assert tp.check_point([0.5, 0.0, 0.20], q, None, 0.28, 0.05, limits) == 'point_low'
    assert tp.check_point(POINTS[0], [0.0, 0.98, 0, 0, 0, 0, 0], None, 0.28, 0.05, limits) == 'point_limits'
    assert tp.check_point(POINTS[1], q, POINTS[1] + 0.01, 0.28, 0.05, limits) == 'point_close'
    assert tp.check_point(POINTS[1], q, POINTS[0], 0.28, 0.05, None) is None


def test_check_path():
    assert tp.check_path(POINTS, 0.28, 60.0) is None
    assert 'at least' in tp.check_path(POINTS[:2], 0.28, 60.0)
    low = POINTS.copy()
    low[1, 2] = 0.2
    assert 'below' in tp.check_path(low, 0.28, 60.0)
    behind = np.vstack([POINTS, [[-0.1, -0.5, 0.4]]])       # 100+ deg around the base
    assert 'around the base' in tp.check_path(behind, 0.28, 60.0)


def test_turned_q_home_faces_the_points():
    q_home = np.array([1.5708, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785])
    home_tcp = np.array([0.0, 0.31, 0.49])                  # heading +90 deg
    side = np.array([[0.5, 0.0, 0.4], [0.5, 0.1, 0.4], [0.5, -0.1, 0.4]])   # heading 0 deg
    q, turn = tp.turned_q_home(q_home, home_tcp, side)
    assert turn == pytest.approx(-math.pi / 2, abs=1e-6)
    assert q[0] == pytest.approx(q_home[0] - math.pi / 2) and np.allclose(q[1:], q_home[1:])


def test_trajectory_visits_the_points_in_order_and_loops():
    start = POINTS[0] + [0.0, 0.0, 0.05]
    traj = tp.TaughtTrajectory(POINTS, start, peak_speed=0.2, min_move_time=1.0, wait_s=0.5)
    assert traj.prefix.name == 'MOVE_TO_START'
    names = [p.name for p in traj.phases]
    assert names == ['MOVE_TO_P2', 'WAIT_AT_P2', 'MOVE_TO_P3', 'WAIT_AT_P3', 'MOVE_TO_P1', 'WAIT_AT_P1']
    p, v, _, phase, _ = traj.evaluate(0.0)
    assert np.allclose(p, start) and phase == 'MOVE_TO_START'
    # at the end of each wait the reference is at the point, at rest
    t = traj.prefix_time
    for phase_obj, end in zip(traj.phases, traj._end_times):
        if not phase_obj.moving:
            p, v, _, _, _ = traj.evaluate(t + end - 1e-6)
            assert np.allclose(p, phase_obj.goal) and np.allclose(v, 0.0)
    # one cycle later it is back at P1
    p, _, _, _, cycle = traj.evaluate(t + traj.cycle_time + 1e-6)
    assert np.allclose(p, POINTS[0], atol=1e-6) and cycle == 1


def test_move_speed_and_minimum_time():
    traj = tp.TaughtTrajectory(POINTS, POINTS[0], peak_speed=0.2, min_move_time=1.0, wait_s=0.5)
    assert traj.prefix is None
    move = traj.phases[0]                                   # P1 -> P2: 0.30 m
    assert move.duration == pytest.approx(1.875 * 0.30 / 0.2)
    peak = max(np.linalg.norm(traj.evaluate(k * 0.01)[1]) for k in range(int(move.duration / 0.01)))
    assert peak == pytest.approx(0.2, rel=0.01)
    assert tp.move_time(0.01, 0.2, 1.0) == 1.0


def test_closest_first_keeps_the_operator_numbering():
    ordered, first = tp.closest_first(POINTS, POINTS[2] + 0.01)
    assert first == 2 and np.allclose(ordered[0], POINTS[2])
    traj = tp.TaughtTrajectory(ordered, POINTS[2], first_index=first)
    assert [p.name for p in traj.phases if p.moving] == ['MOVE_TO_P1', 'MOVE_TO_P2', 'MOVE_TO_P3']


def test_back_and_forth():
    traj = tp.TaughtTrajectory(POINTS, POINTS[0], loop='back_and_forth')
    assert [p.name for p in traj.phases if p.moving] == ['MOVE_TO_P2', 'MOVE_TO_P3', 'MOVE_TO_P2',
                                                         'MOVE_TO_P1']


def test_recovery_rejoins_before_the_next_point():
    traj = tp.TaughtTrajectory(POINTS, POINTS[0], peak_speed=0.2, min_move_time=1.0, wait_s=0.5)
    mid = traj.phases[0].duration / 2                         # halfway P1 -> P2
    p_mid = traj.evaluate(mid)[0].copy()            # evaluate returns its own buffer
    rec = traj.start_recovery(mid, p_mid + [0.0, 0.0, 0.10])  # pushed 10 cm up
    assert rec.name == 'RECOVER_TO_P2'
    p, _, _, _, _ = traj.evaluate(mid)
    assert np.allclose(p, p_mid + [0.0, 0.0, 0.10], atol=1e-6)       # starts from the arm
    p_end = traj.evaluate(mid + rec.duration + 1e-3)[0]
    assert p_end[2] == pytest.approx(0.40, abs=1e-3)          # merged back onto the path (z 0.40)


def test_continuous_loop_does_not_stop():
    start = POINTS[0] + [0.0, 0.0, 0.05]
    traj = tp.TaughtTrajectory(POINTS, start, peak_speed=0.2, min_move_time=1.5, loop='continuous',
                               flyby=0.1)
    assert [p.name for p in traj.phases] == ['MOVE_TO_P2', 'MOVE_TO_P3', 'MOVE_TO_P1']
    # on the straight line at speed away from the points; the blend cuts each point by a few cm
    t0 = traj.prefix_time
    p, v, _, _, _ = traj.evaluate(t0 + traj.phases[0].duration / 2)
    assert np.allclose(p, (POINTS[0] + POINTS[1]) / 2, atol=1e-6) and np.linalg.norm(v) == pytest.approx(0.2)
    assert np.allclose(traj.evaluate(0.0)[0], start)
    # the approach and the speed ramp end at P1's blend
    p, v, _, phase, _ = traj.evaluate(t0 - 1e-6)
    assert phase == 'MOVE_TO_START' and np.linalg.norm(p - POINTS[0]) < 0.03
    # past every point at speed, a few cm from it; reference continuous everywhere (2 cycles, 2 ms steps)
    for k, end in enumerate(traj._end_times):
        p, v, _, _, _ = traj.evaluate(t0 + end)
        assert 0.0 < np.linalg.norm(p - traj.phases[k].goal) < 0.03 and np.linalg.norm(v) > 0.05
    ts = np.arange(0.0, t0 + 2 * traj.cycle_time, 0.002)
    ref = np.array([np.concatenate(traj.evaluate(t)[:3]) for t in ts])
    assert np.max(np.abs(np.diff(ref[:, 3:6], axis=0))) < 0.01       # v jump < 1 cm/s per step
    assert np.max(np.abs(np.diff(ref[:, 6:9], axis=0))) < 0.05       # a jump < 5 cm/s^2 per step
    loop = ts >= t0
    assert np.min(np.linalg.norm(ref[loop, 3:6], axis=1)) > 0.03      # never stops on the loop
    assert np.max(np.linalg.norm(ref[:, 3:6], axis=1)) <= 0.2 + 1e-9     # never above peak_speed
    # recovery rejoins before the point the move heads to
    mid = t0 + traj.phases[0].duration / 2
    p_mid = traj.evaluate(mid)[0].copy()
    rec = traj.start_recovery(mid, p_mid + [0.0, 0.0, 0.10])
    assert rec.name == 'RECOVER_TO_P2'
    assert np.allclose(traj.evaluate(mid)[0], p_mid + [0.0, 0.0, 0.10], atol=1e-6)


def test_preview_is_the_pick_place_preview():
    traj = tp.TaughtTrajectory(POINTS, POINTS[0])
    p, v, a = traj.preview(0.5, 1.0, 0.05, 20)
    assert p.shape == (20, 3) and np.all(np.isfinite(p))
