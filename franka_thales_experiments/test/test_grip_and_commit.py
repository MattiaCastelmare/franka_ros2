"""Unit tests of utils/grip_offset.py and utils/grasp_commit.py (8/11)."""
import numpy as np
from scipy.spatial.transform import Rotation

from franka_thales_experiments.utils.grip_offset import GripOffset, hand_frame
from franka_thales_experiments.utils.grasp_commit import GraspCommit, heading_err


def test_offset_starts_from_prior_and_learns():
    g = GripOffset(prior=(-0.06, 0.0))
    palm = np.array([0.0, 0.5])
    assert np.allclose(g.offset(0.0, palm), hand_frame(palm).T @ np.array([-0.06, 0.0]))
    true = np.array([-0.03, 0.02])  # radial, tangential
    obj = palm + hand_frame(palm).T @ true
    for k in range(60):
        g.update(0.033 * k, palm, obj, 0.0)
    assert np.linalg.norm(g.x - true) < 0.005
    g.end_hold()
    g.reset()  # the next hold starts from what was learnt
    assert np.linalg.norm(g.x - true) < 0.005


def test_offset_rate_limited_and_outliers_ignored():
    g = GripOffset(prior=(-0.06, 0.0), max_rate=0.08)
    palm = np.array([0.0, 0.5])
    g.offset(0.0, palm)
    g.x = np.array([0.04, 0.0])  # a 10 cm change of the estimate
    out = g.offset(0.1, palm)
    assert np.linalg.norm(out - hand_frame(palm).T @ np.array([-0.06, 0.0])) <= 0.08 * 0.1 + 1e-9
    g.reset()
    assert not g.update(0.0, palm, palm + np.array([0.5, 0.0]), 0.0)  # 50 cm away: not this object


def test_commit_needs_agreeing_poses_and_keeps():
    gc = GraspCommit(n_commit=5, window_s=1.0)
    palm = np.zeros(3)
    R0 = Rotation.from_euler('z', 30, degrees=True).as_matrix()
    assert gc.add(0.0, [0, 0, 0.1], R0, palm) is None
    R1 = Rotation.from_euler('z', 100, degrees=True).as_matrix()
    assert gc.add(0.05, [0, 0, 0.1], R1, palm) is None  # one pose alone never turns the gripper
    res = [gc.add(0.1 + 0.05 * k, [0.002 * k, 0, 0.1], R0, palm) for k in range(5)]
    assert 'commit' in res
    p, R = gc.current(0.5, palm)
    assert heading_err(R, R0) < np.radians(5)
    # a different single pose does not switch it
    assert gc.add(0.6, [0, 0, 0.1], R1, palm) is None
    assert heading_err(gc.current(0.6, palm)[1], R0) < np.radians(5)
    # the claws are symmetric: the same heading turned by 180 deg agrees
    R0f = R0 @ np.diag([-1.0, -1.0, 1.0])
    assert gc.add(0.7, [0, 0, 0.1], R0f, palm) == 'keep'
    # no agreeing pose for keep_s: dropped
    assert gc.current(0.7 + 3.1, palm) is None


def test_switch_does_not_stall_the_control_loop():
    """30/11 lab: a switch over a 30-45 pose group held the follow's thread 90-127 ms (the target jumped after it)."""
    import time
    from scipy.spatial.transform import Rotation
    from franka_thales_experiments.utils.grasp_commit import heading_errs
    rng = np.random.default_rng(0)
    Rs = Rotation.random(60, random_state=1).as_matrix()
    assert np.allclose(heading_errs(Rs, Rs), [[heading_err(a, b) for b in Rs] for a in Rs], atol=1e-6)  # arccos near 0: ~1e-8 rad
    gc, palm, t, worst = GraspCommit(n_commit=5, window_s=1.0, n_switch=30, hold_s=0.5), np.array([0.0, 0.55, 0.2]), 0.0, 0.0
    A, B = Rotation.from_euler('xyz', [180, 0, 0], degrees=True), Rotation.from_euler('xyz', [180, 0, 70], degrees=True)
    for k in range(200):
        fam = A if k < 60 or k % 7 == 0 else B   # the committed one still seen now and then: the switch group grows to ~50
        R = (fam * Rotation.from_rotvec(rng.normal(0, 0.03, 3))).as_matrix()
        t0 = time.perf_counter()
        gc.add(t, palm + [0.0, 0.0, 0.1] + rng.normal(0, 0.004, 3), R, palm)
        worst, t = max(worst, time.perf_counter() - t0), t + 1 / 55
    assert worst < 0.02, f'GraspCommit.add took {1e3 * worst:.0f} ms'


def test_switch_needs_distinct_recent_views_of_the_same_pad():
    gc = GraspCommit(n_commit=1, n_switch=3, abs_pad=True, abs_pad_s=0.3, switch_pad_m=0.02)
    palm = np.array([0.5, 0.1, 0.42])
    p = palm + [0., 0., 0.08]
    turn = Rotation.from_euler('z', 60, degrees=True).as_matrix()
    assert gc.add(0., p, np.eye(3), palm) == 'commit'
    assert gc.add(0.01, p, turn, palm) is None
    assert gc.add(0.40, p, turn, palm) is None
    assert gc.add(0.40, p, turn, palm) is None
    assert gc.add(0.42, p + [0.05, 0., 0.], turn, palm) is None
    assert gc.add(0.44, p + [0.01, 0., 0.], turn, palm) is None
    assert gc.add(0.46, p - [0.01, 0., 0.], turn, palm) == 'switch'
    # Keep the new cluster's median even when the tracked palm jitters.
    pos, heading = gc.current(0.48, palm + [0., 0.03, 0.])
    assert np.allclose(pos, p) and np.allclose(heading, turn)


def test_repeated_switch_filter_restarts_with_each_offer():
    gc = GraspCommit(n_commit=1, n_switch=2, abs_pad=True, switch_pad_m=0.02, switch_pad_after=1)
    palm = np.array([0.5, 0.1, 0.42])
    p, q = palm + [0., 0., 0.08], palm + [0.05, 0., 0.08]
    turn = Rotation.from_euler('z', 60, degrees=True).as_matrix()
    for start in [0., 1.]:
        gc.reset()
        assert gc.add(start, p, np.eye(3), palm) == 'commit'
        assert gc.add(start + 0.1, p, turn, palm) is None
        assert gc.add(start + 0.2, q, turn, palm) == 'switch'
        assert gc.add(start + 0.3, p, np.eye(3), palm) is None
        assert gc.add(start + 0.4, q, np.eye(3), palm) is None
        assert gc.add(start + 0.5, q, np.eye(3), palm) == 'switch'


def test_switch_cannot_reuse_old_absolute_pad():
    gc = GraspCommit(n_commit=2, n_switch=2, abs_pad=True)
    old, new = np.array([0.45, 0.1, 0.5]), np.array([0.5, 0.1, 0.5])
    palm = np.array([0.5, 0.1, 0.42])
    turn = Rotation.from_euler('z', 60, degrees=True).as_matrix()
    for i in range(6):
        gc.add(i * 0.02, old, np.eye(3), palm)
    assert gc.add(0.13, new, turn, palm) is None
    assert gc.add(0.15, new, turn, palm) == 'switch'
    p, R = gc.current(0.15, palm)
    assert np.allclose(p, new) and np.allclose(R, turn)


def test_commit_max_turns_one_correction_only():
    """21/12: with max_turns 2 the heading changes once after the first commit, then only the held heading counts."""
    import numpy as np
    from scipy.spatial.transform import Rotation
    from franka_thales_experiments.utils.grasp_commit import GraspCommit, heading_err
    rz = lambda d: Rotation.from_euler('z', d, degrees=True).as_matrix()
    p, palm = np.array([.5, 0., .5]), np.array([.5, 0., .4])
    for limit, final in ((2, 60.), (0, 10.)):
        gc, t = GraspCommit(n_commit=3, n_switch=3, max_turns=limit), 0.
        for deg in (0., 60., 120. if limit == 0 else 0., 10.):
            for _ in range(8):
                t += .02
                gc.add(t, p, rz(deg), palm)
        assert np.degrees(heading_err(gc.R, rz(final))) < 12.
    gc.reset()
    assert gc.turns == 0 and gc.R_held is None
