"""22/11/2026 (the user's note, 171304 at 434-440 s): the active-hand selector's PRESENTED hand rule. The other hand held out still near
the robot becomes active when the active one is gone or out of reach, without needing its onset; an active hand being followed (near
the gripper) never loses the role to it."""
import numpy as np

from franka_thales_experiments.utils import active_hand_selector as AS


class Log:
    def info(self, *a, **k):
        pass


class Node:
    def get_logger(self):
        return Log()


class Stamp:
    def __init__(self, t):
        self.sec, self.nanosec = int(t), int((t - int(t)) * 1e9)


class Res:
    def __init__(self, left, right):
        self.left_hand_landmarks, self.right_hand_landmarks, self.pose_landmarks = left, right, None


def selector():
    s = AS.HandSelector.__new__(AS.HandSelector)
    for name in AS.PARAMS:
        setattr(s, name.replace('interaction_', ''), 0.0)
    s.node = Node()
    s.switch_confirm_frames, s.selector_horizon_s, s.min_closing_m_s, s.strong_closing_m_s = 3, 0.25, 0.03, 0.12
    s.engaged_memory_s, s.engaged_onset_advantage, s.engaged_recovery_advantage, s.history_gap_s = 0.8, 0.2, 0.45, 0.35
    s.proximity_weight, s.reach_weight, s.distance_scale_m, s.reach_scale, s.standby_reach = 0.65, 0.35, 0.30, 0.75, 0.2
    s.switch_margin_m, s.far_ahead_margins, s.min_arm_extension_rate_s, s.engaged_retract_m_s = 0.08, 2.0, 0.12, 0.05
    s.active, s.requested, s.pending, s.pending_count = AS.LEFT, AS.UNKNOWN, AS.UNKNOWN, 0
    s.engaged, s.engaged_seen_s, s.engaged_metric, s.engaged_reach = AS.LEFT, 0.0, None, None
    s.distance_history = {AS.LEFT: AS.deque(maxlen=4), AS.RIGHT: AS.deque(maxlen=4)}
    s.arm_history = {AS.LEFT: AS.deque(maxlen=5), AS.RIGHT: AS.deque(maxlen=5)}
    s.object_seen = {AS.LEFT: None, AS.RIGHT: None}
    s._ee_point = lambda stamp: np.zeros(3)
    s._to_base = lambda p, stamp: np.asarray(p, float)
    s._extension_rate = lambda pose, side, now: None
    s._reach = lambda pose, side: None   # the body cue missing (the hand behind the back: pose wrist not trusted): only proximity
    return s


def run(s, left, right, t0, t1):
    for t in np.arange(t0, t1, 1 / 30):
        a = s.select(Res(left, right), lambda p: p, Stamp(t))[0]
    return a


def test_held_out_hand_takes_over_from_a_far_one():
    s = selector()
    assert run(s, np.array([1.25, 0, 0]), np.array([0.6, 0, 0]), 0.0, 0.4) == AS.LEFT   # not yet (0.5 s)
    assert run(s, np.array([1.25, 0, 0]), np.array([0.6, 0, 0]), 0.4, 1.0) == AS.RIGHT


def test_held_out_hand_takes_over_from_a_gone_one():
    s = selector()
    run(s, np.array([0.5, 0, 0]), None, 0.0, 0.5)
    assert run(s, None, np.array([0.6, 0, 0]), 0.5, 1.9) == AS.LEFT     # the active hand only 1.4 s gone
    assert run(s, None, np.array([0.6, 0, 0]), 1.9, 3.0) == AS.RIGHT


def test_followed_hand_keeps_the_role():
    s = selector()
    assert run(s, np.array([0.4, 0, 0]), np.array([0.6, 0, 0]), 0.0, 3.0) == AS.LEFT
