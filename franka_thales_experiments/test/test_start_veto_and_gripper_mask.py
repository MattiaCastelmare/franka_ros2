"""13/11/2026 lab (lab_voice_20261113_141425): the arm followed an empty hand (a start from the D455 alone, the D405 calling that hand
"empty"), and the give waited 10 s because the object in the gripper was inside the D455 crop around the hand held out."""
import time
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from franka_thales_experiments.follow.release import ReleaseMixin


class Fake(ReleaseMixin):
    def __init__(self):
        self.d405_veto_n, self.d405_veto_win = 4, 0.6
        self.d405_raw = []
        self.d455_t, self.d455_fresh, self.d455_run_t, self.d455_veto_t, self.d405_held_raw_t = -1e9, 0.3, -1e9, -1e9, -1e9
        self.legacy_start, self.look_start = False, False
        self.d405_hits, self.start_d405_n, self.look_n = [], 3, 0
        # 16-17/11 start rules (release.start_ok, d455_strong) off here: this test is about the veto
        self.look_hits, self.look_s, self.d455_start_hits = [], 1.0, 0
        self.d455_start_frac, self.d455_start_conf, self.d455_frames = 0.0, 0.0, []

    def cameras_agree(self, now):   # 19/11: fuse_cameras off (PerceptionMixin.cameras_agree returns None then)
        return None


def test_d405_empty_vetoes_only_with_the_palm_in_view_and_no_held():
    f = Fake()
    f.d405_raw = [(9.6 + 0.1 * k, 2, True) for k in range(4)]
    assert f.d405_says_empty(10.0)
    f.d405_raw[-1] = (9.9, 1, True)  # one "held" of the D405 itself: no veto
    assert not f.d405_says_empty(10.0)
    f.d405_raw = [(9.6 + 0.1 * k, 2, False) for k in range(4)]  # the palm out of the D405 image: it says nothing
    assert not f.d405_says_empty(10.0)
    f.d405_raw = [(9.0 + 0.1 * k, 2, True) for k in range(4)]  # too old
    assert not f.d405_says_empty(10.0)


def test_d455_alone_restarts_only_from_a_new_run_after_a_veto():
    f = Fake()
    f.d455_t, f.d455_run_t = 10.0, 9.0
    assert f.start_ok(10.1)
    f.d455_veto_t = 10.05  # vetoed while the same run of D455 positives goes on
    assert not f.start_ok(10.1)
    f.d455_run_t, f.d455_t = 11.0, 11.0  # a new run (after a gap)
    assert f.start_ok(11.1)


def _mask_node(tcp, palm_far=True, gstate='holding'):
    from franka_thales_experiments.nodes.d455_object import D455Part   # 28/11: a part of object_in_hand
    # the D455 of 13/11 (camera_extrinsics.yaml), 1280x720
    R = Rotation.from_quat([0.18662, 0.718282, -0.646052, -0.178496]).as_matrix()
    n = SimpleNamespace(tcp=np.array(tcp), tcp_t=time.monotonic(), K=(640.0, 640.0, 640.0, 360.0), R=R,
                        t=np.array([0.581033, 1.745462, 0.566453]), mask_r=0.08, mask_below=0.14, mask_keep=0.12,
                        gstate=gstate, gstate_t=time.monotonic(), mask_above=0.10, mask_claws=0.03, mask_r_empty=0.06)  # 18/11: the gripper's state
    return D455Part.mask_gripper, n


def test_gripper_region_covers_the_object_in_the_gripper_not_the_hand():
    mask, n = _mask_node([0.0, 0.367, 0.417])  # TCP at HOME
    img = np.full((720, 1280, 3), 50, np.uint8)
    palm = np.array([-0.03, 0.69, 0.15])  # the hand held out at the give (94 s)
    region = mask(n, img, palm)
    assert region is not None and region.any()
    assert (img == 50).all()  # 13/11: the image is never painted any more (the grey shape was detected as an object)

    def px(p):
        c = n.R.T @ (np.asarray(p) - n.t)
        return int(640 * c[0] / c[2] + 640), int(640 * c[1] / c[2] + 360)
    u, v = px([0.0, 0.367, 0.33])
    assert region[v, u]
    u, v = px(palm)
    assert not region[v, u]


def test_empty_gripper_region_spares_the_hand_followed_under_it():
    """18/11 (17/11 185556 offline: the capsule down to 14 cm under the TCP lay on the hand of the follow, TCP 15 cm over the palm, and
    dropped 12 % of the banana frames): gripper not holding -> the gripper body only, the object in the hand under it stays."""
    mask, n = _mask_node([0.0, 0.5, 0.4], gstate='armed')
    img = np.full((720, 1280, 3), 50, np.uint8)
    palm = np.array([0.0, 0.5, 0.25])
    region = mask(n, img, palm)
    assert region is not None

    def px(p):
        c = n.R.T @ (np.asarray(p) - n.t)
        return int(640 * c[0] / c[2] + 640), int(640 * c[1] / c[2] + 360)
    u, v = px([0.0, 0.5, 0.45])
    assert region[v, u]                    # the gripper body
    u, v = px([0.0, 0.5, 0.29])
    assert not region[v, u]                # an object held 4 cm over the palm, 11 cm under the TCP
    mask_h, n_h = _mask_node([0.0, 0.5, 0.4], gstate='holding')
    assert mask_h(n_h, img, np.array([0.0, 0.75, 0.15]))[v, u]   # holding (a hand held out away from it): what hangs from it is the robot's


def test_no_region_with_the_palm_at_the_gripper():
    mask, n = _mask_node([0.0, 0.5, 0.3])
    img = np.full((720, 1280, 3), 50, np.uint8)
    assert mask(n, img, np.array([0.0, 0.5, 0.2])) is None  # the hand under the gripper: the D405 sees it


def test_detect_drops_an_object_inside_the_gripper_region():
    from franka_thales_experiments.utils import d455_evidence as E

    class FakeYolo:  # a holding hand at the palm and one "object" touching it, in crop coordinates (640x480)
        def infer(self, crop, conf):
            h, w = crop.shape[:2]
            hand = np.zeros((h, w), bool); hand[230:260, 300:360] = True
            obj = np.zeros((h, w), bool); obj[180:235, 310:350] = True
            return np.array([E.HAND_HOLDING, E.HELD]), None, np.array([hand, obj]), np.array([0.8, 0.7])
    bgr = np.zeros((720, 1280, 3), np.uint8)
    palm = (640.0, 360.0)
    assert E.detect(FakeYolo(), bgr, palm)[3] == 1  # touching object seen
    ex = np.zeros((720, 1280), bool)
    ex[:350, 500:800] = True  # the gripper region over the object (full-image coordinates)
    assert E.detect(FakeYolo(), bgr, palm, exclude=ex)[3] == 0  # the robot's own: dropped


def test_d455_open_empty_palm_is_not_an_object():
    """13/11 lab crops (lab_voice_20261113_150833): the empty open palm, class hand_holding 0.56-0.84 and nothing touching it; objects on
    the cabinet behind the hand touching its mask at 0.26-0.34; the objects really held at 0.52-0.89."""
    from franka_thales_experiments.utils.d455_evidence import D455Evidence, HAND_HOLDING
    E = D455Evidence()
    assert not E.positive((HAND_HOLDING, 0.84, 5.0, 0, np.nan, np.nan, 0.0))  # the empty palm
    assert not E.positive((HAND_HOLDING, 0.76, 5.0, 1, 100.0, 100.0, 0.26))   # the tape on the cabinet behind it
    assert E.positive((HAND_HOLDING, 0.48, 5.0, 1, 100.0, 100.0, 0.89))       # the tape roll in the hand
    assert D455Evidence(holding_alone=0.5, need_object=False).positive((HAND_HOLDING, 0.84, 5.0, 0, np.nan, np.nan, 0.0))  # the old rule


def test_veto_holds_until_new_evidence():
    f = Fake()
    f.d405_held_raw_t = -1e9
    f.d455_run_t, f.d455_veto_t = 10.0, 10.5
    assert f.vetoed()
    f.d405_held_raw_t = 11.0  # the D405 itself sees it held
    assert not f.vetoed()
    f.d405_held_raw_t, f.d455_run_t = -1e9, 12.0  # or a new run of D455 positives
    assert not f.vetoed()


def test_follow_band_holds_small_moves_and_follows_large_ones():
    """13/11 (the user: "avoid the small corrections of 1 cm or less, maybe 1.5"): the follow point's displacement dead band."""
    from franka_thales_experiments.follow.targets import TargetMixin
    f = TargetMixin.__new__(TargetMixin)
    f.follow_band_rise = 0.005  # 16/11 param, its default (as before)
    f.follow_band, f.follow_settle_s, f.follow_release_n = 0.015, 0.3, 1
    f.band_hold, f.band_moving, f.band_hist, f.band_out_n, f.band_frame_t = None, True, [], 0, None
    f.tracked_t = 0.0
    p0 = np.array([0.0, 0.6, 0.15])
    f.palm_raw = p0.copy()
    assert np.allclose(f.band_point(p0, 0.0), p0)
    f.tracked_t, f.palm_raw = 0.1, p0 + [0.008, 0.0, 0.0]  # each step a new tracker frame
    assert np.allclose(f.band_point(p0 + [0.008, 0.0, 0.0], 0.1), p0)  # 8 mm: held
    far = p0 + [0.05, 0.0, 0.0]
    f.tracked_t, f.palm_raw = 0.2, far
    assert np.allclose(f.band_point(far, 0.2), far)  # 5 cm: followed at once, no offset
    for k in range(12):  # the hand stops there: held again after the settle time
        f.tracked_t = 0.2 + 0.033 * (k + 1)
        out = f.band_point(far, f.tracked_t)
    assert not f.band_moving and np.allclose(out, far)
    up = far + [0.0, 0.0, 0.008]  # 8 mm upwards (towards the gripper): always followed
    f.tracked_t, f.palm_raw = 1.0, up
    assert np.allclose(f.band_point(up, 1.0), up)


def test_follow_band_ignores_a_one_frame_jump():
    """13/11 (run 165832): a single 16 mm jump of the tracker's palm must not release the band (follow_release_frames 3)."""
    from franka_thales_experiments.follow.targets import TargetMixin
    f = TargetMixin.__new__(TargetMixin)
    f.follow_band_rise = 0.005  # 16/11 param, its default (as before)
    f.follow_band, f.follow_settle_s, f.follow_release_n = 0.015, 0.3, 3
    f.band_hold, f.band_moving, f.band_hist, f.band_out_n, f.band_frame_t = None, True, [], 0, None
    p0 = np.array([0.0, 0.6, 0.15])
    f.tracked_t, f.palm_raw = 0.0, p0.copy()
    f.band_point(p0, 0.0)
    jump = p0 + [0.0, 0.02, 0.0]
    f.tracked_t, f.palm_raw = 0.033, jump
    assert np.allclose(f.band_point(jump, 0.033), p0)  # one frame out: held
    f.tracked_t, f.palm_raw = 0.066, p0.copy()
    assert np.allclose(f.band_point(p0, 0.066), p0)
    far = p0 + [0.05, 0.0, 0.0]
    for k, tt in enumerate((0.1, 0.133, 0.166)):  # three frames out: followed
        f.tracked_t, f.palm_raw = tt, far
        out = f.band_point(far, tt)
    assert np.allclose(out, far)


def test_palm_region_depth_ignores_background_at_the_edges():
    """13/11: the palm at 1.50 m with 1 cm noise, the background (3 m) and the table (1.2 m) around and inside the polygon's edge."""
    from franka_thales_experiments.nodes.hand_tracker import palm_region_depth
    rng = np.random.default_rng(0)
    d = np.full((480, 640), 3000, np.uint16)
    d[200:260, 300:360] = (1500 + rng.normal(0, 10, (60, 60))).astype(np.uint16)  # the palm
    d[200:204, 300:360] = 1200  # the table along one edge
    poly = np.array([[300, 200], [359, 200], [359, 259], [300, 259]], np.float32)
    z = palm_region_depth(d, poly, 0.001)
    assert abs(z - 1.50) < 0.005
    assert palm_region_depth(d, np.array([[10, 10], [12, 10], [12, 12]], np.float32), 0.001) is None  # too small


def test_d455_crop_is_the_same_scene_at_848x480():
    """14/11 (D455 at 848x480 for 60 fps): the crop around the palm covers the same part of the scene as at 1280x720."""
    from franka_thales_experiments.utils import d455_evidence as E
    seen = {}

    class FakeYolo:
        def infer(self, crop, conf):
            seen['crop'] = crop.copy()
            return np.array([], int), None, np.zeros((0,) + crop.shape[:2], bool), np.array([])
    for W, H in ((1280, 720), (848, 480)):
        col = np.tile(np.linspace(0, 1, W, dtype=np.float32), (H, 1))
        bgr = (np.dstack([col] * 3) * 65535).astype(np.uint16)  # each pixel tells its column
        E.detect(FakeYolo(), bgr, (W / 2, H / 2))
        c = seen['crop'][:, :, 0].astype(float) / 65535
        assert seen['crop'].shape[:2] == (480, 640)
        seen[W] = c[240, -1] - c[240, 0]  # the crop's width as a fraction of the image width
    assert abs(seen[1280] - seen[848]) < 0.01 and abs(seen[1280] - 0.25) < 0.01


def test_d405_empty_in_confirm_counts_only_frames_of_the_look():
    """22/11 (16/11 replay at 41.9 s): "your hand looks empty" at the very start of a look, from frames seen before it"""
    f = Fake()
    f.phase, f.phase_t = 'CONFIRM', 9.9
    f.d405_raw = [(9.6 + 0.1 * k, 2, True) for k in range(4)]   # 9.6 .. 9.9: before the look (+0.3 s)
    assert not f.d405_says_empty(10.0)
    f.d405_raw = [(10.25 + 0.05 * k, 2, True) for k in range(4)]  # during the look
    assert f.d405_says_empty(10.45)
