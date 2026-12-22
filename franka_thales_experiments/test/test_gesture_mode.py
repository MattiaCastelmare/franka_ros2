"""24/11/2026 evening: the GESTURE mode (follow/gesture.py). "franka, gesture": the open hand is the reference, the gripper moves in its
own vertical plane by as much as the hand moves, the person's left = the robot's left (they face each other), up = up; only those two
directions; never under the table at the fingers; a hand too fast stops it."""
import numpy as np
import pytest

from franka_thales_experiments.follow.gesture import GestureMixin, gesture_frame, gesture_target, hand_speed, person_left
from franka_thales_experiments.utils.voice_parsing import parse

# the cell: the robot base at the origin, the person in front along +y, the gripper between them at 50 cm, 40 cm high
P0 = np.array([0.0, 0.5, 0.4])
PALM0 = np.array([0.0, 0.9, 0.5])      # the person's open hand, 40 cm further along +y
LIM = dict(lat_max=0.30, up_max=0.25, down_max=0.25)


def test_frame_robot_left():
    # facing +y (towards the person) with z up, the robot's left is -x; the person, facing -y, has its left at +x
    assert np.allclose(gesture_frame(P0), [-1.0, 0.0, 0.0])


def test_my_left_is_its_left():
    # the hand 10 cm to the PERSON's left (+x): the gripper 10 cm to the ROBOT's left (-x): a mirror in the world
    p, (lat, up) = gesture_target(P0, gesture_frame(P0), PALM0, PALM0 + [0.10, 0.0, 0.0], **LIM)
    assert np.allclose(p, P0 + [-0.10, 0.0, 0.0]) and lat == pytest.approx(0.10) and up == pytest.approx(0.0)


def test_my_right_is_its_right():
    p, _ = gesture_target(P0, gesture_frame(P0), PALM0, PALM0 + [-0.07, 0.0, 0.0], **LIM)
    assert np.allclose(p, P0 + [0.07, 0.0, 0.0])


def test_up_and_down_as_they_are():
    left = gesture_frame(P0)
    assert np.allclose(gesture_target(P0, left, PALM0, PALM0 + [0, 0, 0.12], **LIM)[0], P0 + [0, 0, 0.12])
    assert np.allclose(gesture_target(P0, left, PALM0, PALM0 + [0, 0, -0.08], **LIM)[0], P0 + [0, 0, -0.08])


def test_only_the_plane_no_depth():
    # the hand towards the robot (-y) and back: the gripper does not move; only the plane's two directions
    p, _ = gesture_target(P0, gesture_frame(P0), PALM0, PALM0 + [0.0, -0.20, 0.0], **LIM)
    assert np.allclose(p, P0)


def test_diagonal_stays_in_the_plane():
    p, _ = gesture_target(P0, gesture_frame(P0), PALM0, PALM0 + [0.05, 0.15, 0.05], **LIM)
    assert np.allclose(p, P0 + [-0.05, 0.0, 0.05])   # the depth part dropped, the y of the gripper unchanged


def test_limits_and_table():
    left = gesture_frame(P0)
    assert np.allclose(gesture_target(P0, left, PALM0, PALM0 + [1.0, 0, 0], **LIM)[0], P0 + [-0.30, 0, 0])
    assert np.allclose(gesture_target(P0, left, PALM0, PALM0 + [0, 0, 1.0], **LIM)[0], P0 + [0, 0, 0.25])
    # down: 25 cm allowed, but the table at the fingers is at z 0.30: never under it
    p, _ = gesture_target(P0, left, PALM0, PALM0 + [0, 0, -0.20], **LIM, min_z=0.30)
    assert p[2] == pytest.approx(0.30)


def test_hand_speed():
    hist = [(0.0, np.zeros(3)), (0.05, np.array([0.01, 0, 0])), (0.1, np.array([0.03, 0, 0]))]
    assert hand_speed(hist, 0.1) == pytest.approx(0.3)
    assert hand_speed(hist[:1], 0.05) is None


class Log:
    def info(self, *a, **k):
        pass

    warn = info


class Fake(GestureMixin):
    def __init__(self):
        self.q, self.palm_raw, self.fresh = np.zeros(6), PALM0.copy(), True
        self.home = (np.array([0.0, 0.45, 0.45]), np.diag([1.0, -1.0, -1.0]))   # the gripper straight, pointing down
        self.wrist = np.eye(3)
        self.phase, self.phases, self.enabled, self.frozen = 'HOME', [], False, None
        self.descend = self.settle_since = None
        self.gesture_lat_m, self.gesture_up_m, self.gesture_down_m = 0.30, 0.25, 0.25
        self.gesture_max_hand_v, self.gesture_min_z, self.t, self.tracked_t = 1.0, 0.18, 0.0, 0.0
        self.gesture_max_target_v, self.gesture_deadband_m = 0.25, 0.015
        # 27/11: the gesture starts at a reference point in front of the person: a person facing the robot (-y), placed so that the
        # point (21 cm forward, 12 cm to the right hand's side, 6 cm up from the shoulders' middle) is the test's PALM0
        self.gesture_ref, self.gesture_ref_radius_m, self.palm_side, self.palm = (0.21, 0.12, 0.06), 0.12, 2, None
        pf, pl = np.array([0.0, -1.0, 0.0]), np.array([1.0, 0.0, 0.0])
        o = PALM0 - (0.21 * pf - 0.12 * pl + 0.06 * np.array([0.0, 0.0, 1.0]))
        self.body_hist = [(0.0, (o + 0.18 * pl, o - 0.18 * pl, o + 0.1 * pf + [0.0, 0.0, 0.2]))] * 6

    def now(self):
        return self.t

    def hand_fresh(self, now):
        return self.fresh

    def fk(self, q):
        T = np.eye(4)
        T[:3, 3], T[:3, :3] = P0, self.wrist
        return T

    def get_logger(self):
        return Log()

    def set_phase(self, p, why=''):
        self.phase, self.phases = p, self.phases + [(p, why)]


def drive(f, palms, dt=1 / 60):
    for p in palms:
        f.t += dt
        f.palm_raw, f.tracked_t = np.asarray(p, float), f.t
        out = f.gesture_goal(f.t) if f.phase == 'GESTURE' else f.frozen
    return out


def test_start_takes_the_arm_and_the_hand():
    f = Fake()
    assert f.start_gesture() and f.phase == 'GESTURE'
    assert np.allclose(f.gesture['p0'], P0) and np.allclose(f.gesture['palm0'], PALM0)


def test_no_person_no_start():
    f = Fake()
    f.body_hist = []
    assert not f.start_gesture() and f.phase == 'HOME'


def test_waits_for_the_hand_at_the_reference_point():
    # 27/11: no hand needed at the command; the gripper holds until the hand is roughly at the point in front of the person
    f = Fake()
    f.fresh = False
    assert f.start_gesture() and f.phase == 'GESTURE'
    f.fresh = True
    far = PALM0 + [0.30, 0.0, 0.0]                      # the hand 30 cm off the point: nothing moves
    p, _ = drive(f, [far] * 30 + [far + [0.10, 0.0, 0.0]] * 30)
    assert np.allclose(p, P0) and not f.gesture.get('ref_ok')
    near = PALM0 + [0.05, 0.0, 0.0]                     # roughly there (5 cm): the gesture starts from where the hand is
    drive(f, [near] * 20)
    assert f.gesture.get('ref_ok') and np.allclose(f.gesture['palm0'], near, atol=1e-6)


def test_slow_hand_moves_the_gripper():
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    # 10 cm to the person's left in 0.5 s (0.2 m/s)
    p, R = drive(f, [PALM0 + [0.10 * k / 30, 0, 0] for k in range(1, 31)] + [PALM0 + [0.10, 0, 0]] * 40)   # then held: the last step settles
    assert f.phase == 'GESTURE' and np.allclose(p, P0 + [-0.10, 0, 0], atol=1e-6) and np.allclose(R, f.home[1])


def test_fast_hand_stops_where_it_was():
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    drive(f, [PALM0 + [0.05 * k / 30, 0, 0] for k in range(1, 31)] + [PALM0 + [0.05, 0, 0]] * 40)   # 5 cm, slowly, then held
    held = f.gesture['last'].copy()
    p, _ = drive(f, [PALM0 + [0.05 + 0.03 * k, 0, 0] for k in range(1, 11)])   # then 3 cm per frame: 1.8 m/s
    assert f.phase == 'STOP' and 'too fast' in f.phases[-1][1]
    # the jump is seen ~0.1 s late (5-sample median): the target, at most 0.25 m/s, followed it 3 cm at most, and holds there
    assert np.linalg.norm(p - held) <= 0.03 and np.allclose(p, f.frozen[0])


def test_tracker_jumping_to_the_other_hand_stops():
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    drive(f, [PALM0] * 10)
    drive(f, [PALM0 + [0.40, 0, 0]] * 10)        # the other hand, 40 cm away, from one frame to the next
    assert f.phase == 'STOP'
    assert np.linalg.norm(f.frozen[0] - P0) <= 0.03


def test_noisy_still_hand_keeps_going_and_trembles_little():
    # the measured noise of the raw palm (a few mm, sometimes 1-2 cm): the mode goes on, the gripper moves under 1 cm
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    rng = np.random.default_rng(0)
    p, _ = drive(f, [PALM0 + np.clip(rng.normal(0, 0.004, 3), -0.015, 0.015) for _ in range(300)])
    assert f.phase == 'GESTURE' and np.allclose(p, P0)   # the dead band: a still hand, the gripper does not move at all


def test_hand_lost_holds():
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    drive(f, [PALM0 + [0.05 * k / 30, 0, 0] for k in range(1, 31)] + [PALM0 + [0.05, 0, 0]] * 40)
    f.fresh = False
    p, _ = drive(f, [PALM0 + [0.20, 0, 0]] * 30)   # not fresh: ignored
    assert f.phase == 'GESTURE' and np.allclose(p, P0 + [-0.05, 0, 0], atol=1e-6)


@pytest.mark.parametrize('text, intent', [
    ('Franka, gesture.', 'gesture'),
    ('Franka, gestures', 'gesture'),
    ('Franka gesture mode', 'gesture'),
    ('Franka, thumb gestures', 'gestures_on'),
    ('Franka, gestures on', 'gestures_on'),
    ('Franka, no gestures', 'gestures_off'),
    ('Franka, gestures off', 'gestures_off'),
])
def test_voice(text, intent):
    assert parse(text)[0] == intent


def test_straight_gripper_even_if_the_wrist_was_turned():
    # twin 181644: "gesture" arrived in a "no" shake (the wrist turned): the gripper stayed crooked the whole mode. Now: the home orientation
    f = Fake()
    c, sn = np.cos(0.6), np.sin(0.6)
    f.wrist = np.array([[c, -sn, 0.0], [sn, c, 0.0], [0.0, 0.0, 1.0]]) @ np.diag([1.0, -1.0, -1.0])
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    p, R = drive(f, [PALM0 + [0.0, 0.0, 0.05]] * 20)
    assert np.allclose(R, f.home[1]) and np.allclose(p, P0 + [0, 0, 0.05], atol=1e-6)


def test_sideways_move_stays_level():
    # the user: "cartesian, no going up and down": a sideways move with the hand bobbing 1 cm up and down: the gripper's height stays put
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    zs = []
    for k in range(1, 61):
        f.t += 1 / 60
        f.palm_raw, f.tracked_t = PALM0 + [0.12 * k / 60, 0.0, 0.01 * np.sin(k / 4)], f.t
        p, _ = f.gesture_goal(f.t)
        zs.append(p[2])
    drive(f, [PALM0 + [0.12, 0.0, 0.0]] * 40)
    assert np.allclose(zs, P0[2])                              # never moved up or down
    assert abs(f.gesture['last'][0] - (P0[0] - 0.12)) <= 0.002  # the 12 cm to the person's left reached (the last step once still)
    assert f.gesture['last'][2] == pytest.approx(P0[2])        # and still level


def test_raise_the_hand_moves_up():
    # up / down when the hand is raised / lowered on its own: followed
    f = Fake()
    f.start_gesture()
    drive(f, [PALM0] * 10)   # the hand held still a moment after "gesture": the reference
    p, _ = drive(f, [PALM0 + [0.0, 0.0, 0.10 * k / 60] for k in range(1, 61)] + [PALM0 + [0, 0, 0.10]] * 40)
    assert np.allclose(p, P0 + [0, 0, 0.10], atol=0.002)


def test_reference_is_the_median_not_one_noisy_sample():
    # twin 182403: the command came on a raw palm 2 cm low: the still hand read as raised, the gripper rose 2.2 cm. Now the reference is the
    # median of the first 5 samples: one bad sample at the command moves nothing
    f = Fake()
    f.palm_raw = PALM0 + [0.0, 0.0, -0.02]        # the sample of the command, 2 cm low
    f.start_gesture()
    rng = np.random.default_rng(1)
    p, _ = drive(f, [PALM0 + np.clip(rng.normal(0, 0.003, 3), -0.008, 0.008) for _ in range(120)])
    assert np.allclose(p, P0)


def test_gripper_to_one_side_still_one_to_one():
    # twin 182736: the gripper 24 cm to the side, its axis 35 deg off the person's: 10 cm of hand gave 7.4 cm. The person's left from the hand
    p0 = np.array([-0.24, 0.30, 0.40])
    pl = person_left(PALM0)
    p, (lat, up) = gesture_target(p0, gesture_frame(p0), PALM0, PALM0 + 0.10 * pl, **LIM, pleft=pl)
    assert lat == pytest.approx(0.10) and np.linalg.norm(p - p0) == pytest.approx(0.10)
    assert np.dot(p - p0, gesture_frame(p0)) == pytest.approx(0.10)   # along the robot's own left


def test_lab_114913_my_left_is_its_left():
    # 25/11 lab: the user beside the robot facing the D455 moved the hand to their left: 14 cm in -x, 9 in +y (palm [-35.9, 87.8] ->
    # [-49.8, 96.6] cm). The D455 image's right (the person's left) from camera_extrinsics.yaml: the robot must go to ITS left
    from scipy.spatial.transform import Rotation
    cam_right = Rotation.from_quat([0.285835, 0.722649, -0.590582, -0.217461]).as_matrix()[:, 0]
    palm0, palm = np.array([-0.359, 0.878, 0.439]), np.array([-0.498, 0.966, 0.461])
    p0 = np.array([0.0, 0.367, 0.417])
    pl = person_left(palm0, cam_right)
    p, (lat, up) = gesture_target(p0, gesture_frame(p0), palm0, palm, **LIM, pleft=pl)
    assert lat > 0.12
    assert np.dot(p - p0, gesture_frame(p0)) > 0.12   # along the robot's left (-x at home)
    assert p[0] < p0[0]


def test_goal_faster_than_the_tracker_still_waits_and_still_stops():
    # 22/12 lab: the goal at 100 Hz, the tracker at 60: the cycles without a new palm skipped the wait and moved the gripper
    def drive2(f, palms):
        for p in palms:
            f.t += 1 / 120
            f.palm_raw, f.tracked_t = np.asarray(p, float), f.t
            f.gesture_goal(f.t)
            f.t += 1 / 120
            if f.phase == 'GESTURE':
                f.gesture_goal(f.t)   # no new sample
    f = Fake()
    f.gesture_3d = True
    f.start_gesture()
    low = PALM0 + [0.0, 0.0, -0.45]                       # the hand on the table, then raised to 20 cm from the point
    drive2(f, [low] * 20 + [low + [0.0, 0.0, 0.25 * k / 30] for k in range(31)] + [PALM0 + [0.0, 0.0, -0.20]] * 60)
    assert np.allclose(f.gesture['last'], P0) and not f.gesture.get('ref_ok') and f.phase == 'GESTURE'
    drive2(f, [PALM0] * 20)
    assert f.gesture.get('ref_ok')
    drive2(f, [PALM0 + [0.0, 0.0, -0.45]] * 10)           # the tracker on the other hand
    assert f.phase == 'STOP' and np.linalg.norm(f.frozen[0] - P0) <= 0.04


def test_waits_for_a_still_hand_and_starts_gently():
    f = Fake()
    f.gesture_3d, f.gesture_ref_still_s, f.gesture_max_target_acc = True, 0.4, 0.6
    f.start_gesture()
    drive(f, [PALM0 + [0.0, 0.0, -0.10 + 0.006 * k] for k in range(20)])   # crossing the point: not a start
    assert not f.gesture.get('ref_ok')
    drive(f, [PALM0] * 40)
    assert f.gesture.get('ref_ok')
    P = []
    for k in range(120):
        P.append(drive(f, [PALM0 + [0.0, 0.0, min(0.10, 0.0033 * k)]])[0])
    v = np.linalg.norm(np.diff(P, axis=0), axis=1) * 60
    assert np.abs(np.diff(v)).max() * 60 <= 0.65 and v.max() <= 0.251 and abs(P[-1][2] - P0[2] - 0.10) < 0.01
