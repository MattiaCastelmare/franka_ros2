#!/usr/bin/env python3
"""Hand / held-object detector of object_in_hand: YOLO11s-seg with three classes (hand_free,
hand_holding, held_object). The outline is the network's mask.

YoloHands(weights)(bgr, depth, palm_px, palm_z, fx, keep=False, nearest=False) -> (observed, obj | None),
obj = {'mask', 'hand', 'score'}. The hand: the box containing the palm pixel (D405 nearest: the box nearest the palm);
its object: the held_object overlapping the hand mask dilated ~1 cm, kept if the hand is 'holding' or the object
score >= OBJ_CONF. weights: .pt or a TensorRT .engine.
Needs ultralytics==8.4.192."""

import os
import types

import cv2
import numpy as np

from franka_thales_experiments.utils import object_detection as G

HAND_FREE, HAND_HOLDING, HELD = 0, 1, 2
TOUCH_PX = 15  # hand mask dilation to find the object it holds
WHOLE_CONF = 0.25  # D405, whole image
# No hand found: a held_object at the D455 palm (projected into the D405) counts as held (a container hiding the hand);
# only with a fresh D455 palm.
PALM_FB_SCORE, PALM_FB_R_PX, PALM_FB_DZ_M, PALM_FB_MIN_PX, PALM_FB_HAND_M = 0.5, 60.0, 0.12, 500, 0.07
WHOLE_MAX_HAND_Z = 0.65  # D405, whole image: farther than this a "hand" is a leg or a shoe on the floor (6/11 bags, after every release)
WHOLE_DEPTH_FAR_M = 0.15  # the same, object nearer to the camera than the hand
WHOLE_DEPTH_M = 0.06  # D405, whole image: median depth of the object and of the hand it touches
WHOLE_BELOW_M = 0.10  # D405, whole image: the whole object mask at most this farther than the hand (14/11: objects lying under the hand)
OBJ_CONF = float(os.environ.get('HANDOVER_OBJ_CONF', '0.5'))  # a hand not called "holding" still gets the object touching it when the model is this sure of the object
# 7/12/2026: HANDOVER_OBJ_CONF=0.3 (H2R bench, mask=realac: the active-hand rule at 0.3 finds the object in 92 % of the user's 50
# lab frames instead of 88 %, the same IoU, no false alarm accepted; kept for both evaluators on mean and worst case). Default 0.5.
# A hand classed HOLDING (>= HOLD_CLASS_SCORE) holds the touching object when part of it is at the hand's depth where
# they touch (the CONTACT_Q quantile within WHOLE_DEPTH_M): an object held at its end extends far behind. Other hands
# keep the median test; the whole-object test (nothing lying under the hand) for both.
HOLD_CLASS_SCORE = 0.6
# Size test: the object at most WHOLE_MAX_OBJ_HAND hands in the image (2.5 dropped books / tablets held close).
WHOLE_MAX_OBJ_HAND = 4.0
CROP_BEHIND_M = 0.10   # crop mode (the D455): see __call__
CONTACT_Q = 15.0


class YoloHands:
    def __init__(self, weights, imgsz=640, conf=0.3):
        self.last_best = None  # pixel of the object chosen in the last frame
        from ultralytics import YOLO
        self.model, self.imgsz, self.conf = YOLO(weights, task='segment'), imgsz, conf
        self.predictor = types.SimpleNamespace(calls=0)  # forwards, as the node's counters
        dummy = np.zeros((480, 480, 3), np.uint8)
        for _ in range(3):  # CUDA / TensorRT set-up now, not on the first hand
            self.infer(dummy)

    def infer(self, bgr, conf=None):
        """(classes, boxes xyxy, masks bool in the image size, scores)"""
        self.predictor.calls += 1
        # 13/11: quantize=16 (FP16) instead of the deprecated half=True, which printed a warning at every frame (ultralytics 8.4)
        r = self.model(bgr, imgsz=self.imgsz, conf=self.conf if conf is None else conf, quantize=16, retina_masks=True,
                       verbose=False)[0]
        if r.masks is None or not len(r.boxes):
            return np.zeros(0, int), np.zeros((0, 4)), np.zeros((0,) + bgr.shape[:2], bool), np.zeros(0)
        return (r.boxes.cls.cpu().numpy().astype(int), r.boxes.xyxy.cpu().numpy(),
                r.masks.data.cpu().numpy() > 0.5, r.boxes.conf.cpu().numpy())

    def palm_fallback(self, cls, masks, score, depth, palm_px, palm_z, fx):
        """22/11: an object mask at the palm point and depth, with no hand found (see PALM_FB_*); its detection dict or None. The hand
        under it: a disc of PALM_FB_HAND_M around the palm point, for the grasp's finger rules (the hand there, not seen)."""
        h, w = depth.shape
        k = w / 640.0
        u0, v0 = int(round(palm_px[0])), int(round(palm_px[1]))
        best = None
        for o in np.flatnonzero(cls == HELD):
            if score[o] < PALM_FB_SCORE or masks[o].sum() < PALM_FB_MIN_PX * k * k:
                continue
            if 0 <= v0 < h and 0 <= u0 < w and masks[o][v0, u0]:
                d = 0.0
            else:
                vs, us = np.nonzero(masks[o])
                d = float(np.min(np.hypot(us[::4] - palm_px[0], vs[::4] - palm_px[1])))
            if d > PALM_FB_R_PX * k:
                continue
            zo = depth[masks[o]]
            zo = zo[zo > 0.05]
            if zo.size < 50 or abs(float(np.median(zo)) - palm_z) > PALM_FB_DZ_M:
                continue
            if best is None or score[o] > score[best]:
                best = o
        if best is None:
            return None
        r = PALM_FB_HAND_M * (fx or 385.0 * k) / max(palm_z, 0.05)
        yy, xx = np.ogrid[:h, :w]
        disc = (xx - palm_px[0]) ** 2 + (yy - palm_px[1]) ** 2 <= r * r
        self.hands_mask = disc
        return {'mask': masks[best], 'hand': disc, 'score': float(score[best]), 'hand_px': (float(palm_px[0]), float(palm_px[1])),
                'hand_z': float(palm_z), 'palm_fallback': True}

    def whole_image(self, bgr, depth, palm_px, fx=None, palm_z=None):
        """D405: one pass on the whole image (a wrong palm moves the crop off the hand). Object = a held_object touching a
        detected hand at its depth; a held_object alone does not count (the network finds some on the background)."""
        cls, box, masks, score = self.infer(np.ascontiguousarray(bgr), WHOLE_CONF)
        hands = []
        for i in np.flatnonzero(cls != HELD):
            z = depth[masks[i]]
            z = z[z > 0.05]
            if z.size and np.median(z) <= WHOLE_MAX_HAND_Z:
                hands.append(i)
        hands = np.array(hands, int)
        self.saw_object = bool((cls == HELD).any())
        self.hands_mask = np.any(masks[hands], axis=0) if len(hands) else None  # for the grasp map: what the closing fingers must avoid
        self.best_object = None  # (u, v, z) of the likeliest object in the image, touching a hand or not: did it move with the hand?
        objs = np.flatnonzero(cls == HELD)
        if len(objs):
            # First the object touching a hand, then the one nearest the last chosen, then the score.
            pick = objs
            if len(hands):
                near_hand = cv2.dilate(np.any(masks[hands], axis=0).astype(np.uint8), np.ones((TOUCH_PX, TOUCH_PX), np.uint8)) > 0
                on_hand = [j for j in objs if (masks[j] & near_hand).any()]
                pick = np.array(on_hand, int) if on_hand else objs
            if pick is objs and self.last_best is not None:
                centres = (box[objs, :2] + box[objs, 2:]) / 2.0
                d = np.hypot(*(centres - np.asarray(self.last_best)).T)
                if d.min() < 80.0:
                    pick = objs[[int(np.argmin(d))]]
            j = int(pick[np.argmax(score[pick])])
            vo, uo = np.nonzero(masks[j])
            zo = depth[vo, uo]
            ok = zo > 0.05
            if ok.sum() > 20:
                self.best_object = (float(np.median(uo[ok])), float(np.median(vo[ok])), float(np.median(zo[ok])))
                self.last_best = (float(np.median(uo[ok])), float(np.median(vo[ok])))
        if not len(hands):
            if palm_z is not None and palm_z > 0.05:   # 22/11: the hand hidden under the object, the palm known from the D455
                fb = self.palm_fallback(cls, masks, score, depth, palm_px, palm_z, fx)
                if fb is not None:
                    return True, fb
            return False, None  # no hand in view: no evidence either way
        # Touching masks and median depths within 6 cm (box proximity called an object on the table under an empty hand held).
        centre = (box[:, :2] + box[:, 2:]) / 2.0
        i = int(hands[np.argmin(np.hypot(*(centre[hands] - np.asarray(palm_px)).T))])
        z_hand = depth[masks[i]]
        z_hand = z_hand[z_hand > 0.05]
        z_ref = float(np.median(z_hand)) if z_hand.size else None
        touch = cv2.dilate(masks[i].astype(np.uint8), np.ones((TOUCH_PX, TOUCH_PX), np.uint8)) > 0
        touching = [j for j in np.flatnonzero(cls == HELD) if (masks[j] & touch).any()]
        if not touching:
            return True, None
        o = max(touching, key=lambda j: score[j])
        if cls[i] != HAND_HOLDING and score[o] < OBJ_CONF:
            return True, None
        size = lambda b: max(b[2] - b[0], b[3] - b[1])
        if size(box[o]) > WHOLE_MAX_OBJ_HAND * size(box[i]) or masks[o].sum() < 20:
            return True, None
        # Depths compared where the two masks touch (the hand mask takes the sleeve too).
        near_o = masks[o] & touch
        near_h = masks[i] & (cv2.dilate(masks[o].astype(np.uint8), np.ones((2 * TOUCH_PX + 1, 2 * TOUCH_PX + 1), np.uint8)) > 0)
        zo, zh = depth[near_o], depth[near_h]
        zo, zh = zo[zo > 0.05], zh[zh > 0.05]
        # Signed: a held object can stand nearer the camera than the hand; left on a table the hand is the nearer one.
        if zo.size < 10 or zh.size < 10:
            return True, None
        holding = cls[i] == HAND_HOLDING and score[i] >= HOLD_CLASS_SCORE
        z_obj = float(np.percentile(zo, CONTACT_Q)) if holding else float(np.median(zo))
        self.last_contact_dz = z_obj - float(np.median(zh))
        if not -WHOLE_DEPTH_FAR_M <= self.last_contact_dz <= WHOLE_DEPTH_M:
            return True, None  # e.g. an object left on the table, seen next to the hand above it
        # The whole object mask at most WHOLE_BELOW_M farther from the camera than the hand (objects lying on the cabinet
        # under the fingers; held ones are at most 8 cm below).
        za = depth[masks[o]]
        za = za[za > 0.05]
        if za.size >= 10 and z_ref is not None and float(np.median(za)) - z_ref > WHOLE_BELOW_M:
            return True, None
        v, u = np.nonzero(masks[i])
        return True, {'mask': masks[o], 'hand': masks[i], 'score': float(score[o]), 'hand_px': (float(u.mean()), float(v.mean())),
                      'hand_z': z_ref}

    def __call__(self, bgr, depth, palm_px, palm_z, fx, keep=False, nearest=False, palm_ok=False, pre=None):
        """pre (28/11): (rect, size, conf) -> (cls, box, masks, score) of an inference already run on this image (one YOLO on the
        D455 shared with the D455 part, utils/shared_inference.py), instead of running the network on this crop."""
        if nearest:   # 22/11: palm_ok = the palm is the D455's of now (not a remembered or a made-up one): the hidden-hand fallback
            return self.whole_image(bgr, depth, palm_px, fx, palm_z if palm_ok else None)
        h, w = depth.shape
        r = int(G.CROP_M * fx / palm_z)
        x0, y0 = max(0, int(palm_px[0]) - r), max(0, int(palm_px[1]) - r)
        x1, y1 = min(w, int(palm_px[0]) + r), min(h, int(palm_px[1]) + r)
        if x1 - x0 < 32 or y1 - y0 < 32:
            return False, None
        if pre is not None:
            cls, box, masks, score = pre((x0, y0, x1, y1), (x1 - x0, y1 - y0), self.conf)
        else:
            cls, box, masks, score = self.infer(np.ascontiguousarray(bgr[y0:y1, x0:x1]))
        box = box + [x0, y0, x0, y0]
        off = lambda j: np.hypot(np.clip(palm_px[0], box[j, 0], box[j, 2]) - palm_px[0],
                                 np.clip(palm_px[1], box[j, 1], box[j, 3]) - palm_px[1])
        hands = [j for j in np.flatnonzero(cls != HELD) if off(j) <= (G.NEAR_HAND_PX if nearest else 0.0)]
        if not hands:
            return False, None  # active hand not seen: no evidence either way
        i = min(hands, key=off) if nearest else max(hands, key=lambda j: score[j])

        def full(m):
            out = np.zeros((h, w), bool)
            out[y0:y1, x0:x1] = m
            return out
        touch = cv2.dilate(masks[i].astype(np.uint8), np.ones((TOUCH_PX, TOUCH_PX), np.uint8)) > 0
        objs = [(int((masks[j] & touch).sum()), j) for j in np.flatnonzero(cls == HELD)]
        objs = [(n, j) for n, j in objs if n > 0]
        if not objs:
            return True, None
        o = max(objs)[1]
        # The object itself at OBJ_CONF at least, touching the hand, whatever the hand class (an open palm is often called
        # holding).
        if score[o] < OBJ_CONF:
            return True, None
        # the gates: not much larger than the hand, mostly near the palm depth, not a speck
        size = lambda b: max(b[2] - b[0], b[3] - b[1])
        obj, hand = full(masks[o]), full(masks[i])
        if size(box[o]) > G.MAX_OBJ_HAND * size(box[i]) or obj.sum() < 20:
            return True, None
        z = depth[obj]
        z = z[z > 0.1]
        if z.size and np.mean(np.abs(z - palm_z) < G.DEPTH_BAND_M) < G.MIN_IN_BAND:
            return True, None
        # Where it touches the hand the object at most CROP_BEHIND_M farther, WHOLE_DEPTH_FAR_M nearer than the hand.
        near_o = obj & full(touch)
        near_h = hand & (cv2.dilate(obj.astype(np.uint8), np.ones((2 * TOUCH_PX + 1, 2 * TOUCH_PX + 1), np.uint8)) > 0)
        zo, zh = depth[near_o], depth[near_h]
        zo, zh = zo[zo > 0.1], zh[zh > 0.1]
        if zo.size >= 10 and zh.size >= 10 and not -WHOLE_DEPTH_FAR_M <= float(np.median(zo)) - float(np.median(zh)) <= CROP_BEHIND_M:
            self.n_depth_veto = getattr(self, 'n_depth_veto', 0) + 1
            return True, None
        return True, {'mask': obj, 'hand': hand, 'score': float(score[o])}
