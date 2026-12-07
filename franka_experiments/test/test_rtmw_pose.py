"""RTMW -> MediaPipe landmarks and the person choice of utils/rtmw_pose.py (no GPU needed)."""
import numpy as np

from franka_experiments.utils.rtmw_pose import (
    LEFT_HAND, RIGHT_HAND, choose_person, human_score, to_mediapipe)


def _person(scores=0.9):
    k = np.zeros((133, 2))
    k[:, 0] = 1.0 + np.arange(133) * 2.0      # every keypoint at its own pixel
    k[:, 1] = 1.0 + np.arange(133) * 1.0
    return k, np.full(133, scores)


def test_index_is_the_fingertip_and_wrist_the_hand_model():
    k, s = _person()
    lm = to_mediapipe(k, s, 1000, 500)
    # 19/20 (MediaPipe left/right index) = hand keypoint 8 (index tip) of each hand
    assert np.allclose(lm[19, :2], k[LEFT_HAND + 8] / [1000, 500])
    assert np.allclose(lm[20, :2], k[RIGHT_HAND + 8] / [1000, 500])
    # 15/16 wrist = hand keypoint 0
    assert np.allclose(lm[15, :2], k[LEFT_HAND] / [1000, 500])
    assert np.allclose(lm[16, :2], k[RIGHT_HAND] / [1000, 500])
    # shoulders, elbows, hips from the COCO body
    for mp_id, coco in ((11, 5), (12, 6), (13, 7), (14, 8), (23, 11), (24, 12)):
        assert np.allclose(lm[mp_id, :2], k[coco] / [1000, 500])


def test_ablation_options():
    k, s = _person()
    lm = to_mediapipe(k, s, 1000, 500, hand_point='index_mcp', wrist='body')
    assert np.allclose(lm[19, :2], k[LEFT_HAND + 5] / [1000, 500])
    assert np.allclose(lm[15, :2], k[9] / [1000, 500])
    assert np.allclose(lm[16, :2], k[10] / [1000, 500])


def test_all_33_filled_and_visibility_mapping():
    k, s = _person()
    s[7] = 0.66      # an occluded elbow's typical score
    s[5] = 0.3
    lm = to_mediapipe(k, s, 1000, 500, score_low=0.5, score_high=0.9)
    assert lm.shape == (33, 3)
    assert np.all(lm[:, :2] > 0.0)          # no landmark left at (0, 0): the filter scales by their box
    assert np.isclose(lm[13, 2], 0.4)       # 0.66 -> the tracker's keep threshold
    assert lm[11, 2] == 0.0                 # below score_low
    assert np.isclose(lm[0, 2], 1.0)        # 0.9 -> 1


def test_human_score_low_on_a_faceless_handless_body():
    _, s = _person(0.9)
    assert human_score(s) > 0.85
    s[23:] = 0.1
    assert human_score(s) < 0.2


def test_choose_keeps_tracked_else_largest_human_away_from_rejected():
    centres = [[100, 100], [400, 100], [700, 100]]
    humans = [0.9, 0.2, 0.9]
    areas = [10.0, 99.0, 50.0]
    # nothing tracked: the largest human-looking one (index 1 is not human enough)
    assert choose_person(centres, humans, areas, None, None, 50, 0.5) == 2
    # tracked near index 1 (its human score does not matter once tracked)
    assert choose_person(centres, humans, areas, np.array([410, 95]), None, 50, 0.5) == 1
    # the largest one's place rejected (reset): the other
    assert choose_person(centres, humans, areas, None, np.array([700, 100]), 50, 0.5) == 0
    # nobody human enough
    assert choose_person(centres, [0.1] * 3, areas, None, None, 50, 0.5) is None
    assert choose_person([], [], [], None, None, 50, 0.5) is None


def test_fingertip_through_a_gap_takes_the_wrist_depth():
    from franka_experiments.utils.human_measurement import ArmMeasurer
    m = ArmMeasurer(("shoulder", "elbow", "wrist", "index"), 0.4, 2, 0.1, 4.0, 0.03, 0.12,
                    measurement_model="pinhole", pixel_std_px=4.5, depth_std_m=0.03, depth_std_quad=0.0015)
    m.set_intrinsics(425.0, 425.0, 424.0, 240.0)
    tf = (np.eye(3), np.zeros(3))
    pixels = {0: (300, 200), 1: (350, 260), 2: (400, 300), 3: (420, 310)}
    own = np.array([1.6, 1.5, 1.3, 1.9])          # index 0.6 m behind the wrist: the wall
    pos, depths, covs, borrowed = m.deproject_arm(pixels, own, tf)
    assert np.isclose(pos[3, 2], 1.9) and not borrowed[3]      # off by default (MediaPipe)
    m.index_gap_m = 0.25
    pos, depths, covs, borrowed = m.deproject_arm(pixels, own, tf)
    assert np.isclose(pos[3, 2], 1.3) and borrowed[3] and np.isclose(depths[3], 1.3)
    assert not borrowed[:3].any() and np.isclose(own[3], 1.9)  # own_depths untouched
    own_ok = np.array([1.6, 1.5, 1.3, 1.45])     # within a hand of the wrist: its own depth
    pos, _, _, borrowed = m.deproject_arm(pixels, own_ok, tf)
    assert np.isclose(pos[3, 2], 1.45) and not borrowed[3]


def _nms_reference(boxes, scores, iou_thr, score_thr, max_boxes):
    """The ONNX NonMaxSuppression semantics, written plainly."""
    def iou(a, b):
        lo, hi = np.maximum(np.minimum(a[:2], a[2:]), np.minimum(b[:2], b[2:])), \
            np.minimum(np.maximum(a[:2], a[2:]), np.maximum(b[:2], b[2:]))
        inter = np.prod(np.clip(hi - lo, 0, None))
        area = lambda x: np.prod(np.abs(x[2:] - x[:2]))
        return inter / (area(a) + area(b) - inter)
    keep = []
    for i in sorted(range(len(scores)), key=lambda i: -scores[i]):
        if scores[i] > score_thr and all(iou(boxes[i], boxes[j]) <= iou_thr for j in keep):
            keep.append(i)
        if len(keep) == max_boxes:
            break
    return keep


def test_host_nms_is_the_onnx_one():
    from franka_experiments.utils.rtmw_pose import nms_numpy
    rng = np.random.default_rng(3)
    for _ in range(50):
        n = rng.integers(0, 40)
        centres, size = rng.uniform(0, 100, (n, 2)), rng.uniform(5, 30, (n, 2))
        boxes = np.hstack((centres, centres + size))
        scores = rng.uniform(0, 1, n)
        assert list(nms_numpy(boxes, scores, 0.65, 0.3, 200)) == _nms_reference(boxes, scores, 0.65, 0.3, 200)
        assert len(nms_numpy(boxes, scores, 0.65, 0.0, 3)) <= 3


def test_host_nms_session_output_is_the_graphs(monkeypatch):
    """dets (1, n, 5) best first and labels (1, n), the NMS per class, from the cut graph's boxes and scores."""
    from franka_experiments.utils.rtmw_pose import HostNmsSession
    session = HostNmsSession.__new__(HostNmsSession)
    session.iou, session.score_thr, session.max_boxes = 0.65, 0.3, 200
    session._outputs = ['b', 's']
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], float)[None]
    scores = np.zeros((1, 3, 3))
    scores[0, 0] = [0.9, 0.8, 0.2]          # class 0: the second overlaps the first (IoU 0.68), the third too low
    scores[0, 2] = [0.0, 0.0, 0.95]         # class 2: the far box
    session.session = type('S', (), {'run': lambda self, names, feed: [boxes, scores]})()
    dets, labels = session.run(None, {})
    assert dets.shape == (1, 2, 5) and labels.tolist() == [[2, 0]]
    assert np.allclose(dets[0, :, 4], [0.95, 0.9]) and np.allclose(dets[0, 1, :4], [0, 0, 10, 10])
