"""22/11/2026 (the user: "the red container covers the hand in the D405, but it should know where the palm is and segment it"): the D405
decision with no hand found: a held_object mask at the palm point and depth (the D455 palm projected) is an object in the hand."""
import numpy as np

from franka_thales_experiments.utils import yolo_hands as YH


def det():
    d = YH.YoloHands.__new__(YH.YoloHands)
    d.hands_mask = None
    return d


def scene(cx, cy, z_obj):
    cls = np.array([YH.HELD])
    masks = np.zeros((1, 480, 640), bool)
    masks[0, cy - 60:cy + 60, cx - 90:cx + 90] = True
    depth = np.full((480, 640), 1.2, np.float32)
    depth[masks[0]] = z_obj
    return cls, masks, np.array([0.8]), depth


def test_object_on_the_palm_is_held():
    cls, masks, score, depth = scene(320, 240, 0.30)
    r = det().palm_fallback(cls, masks, score, depth, (330.0, 250.0), 0.32, 385.0)
    assert r is not None and r['palm_fallback'] and r['hand'].sum() > 0


def test_object_away_from_the_palm_or_at_another_depth_is_not():
    cls, masks, score, depth = scene(320, 240, 0.30)
    assert det().palm_fallback(cls, masks, score, depth, (560.0, 60.0), 0.32, 385.0) is None    # 200+ px away
    assert det().palm_fallback(cls, masks, score, depth, (330.0, 250.0), 0.55, 385.0) is None   # 25 cm deeper than the palm
    assert det().palm_fallback(cls, masks, np.array([0.3]), depth, (330.0, 250.0), 0.32, 385.0) is None   # unsure object
