#!/usr/bin/env python3
"""Light hand / held-object detector for the grasp node (object_detector:=yolo): a YOLO11s-seg network with three classes
(hand_free, hand_holding, held_object), trained in .hand_tmp/hoi_yolo (31/10/2026, run11_ep1). Same call, same palm-centred
crop (CROP_M) and the same gates of Hands23._detect, so the rest of the node (confirm / release, measure, /handover/hand_object,
grasp region) is unchanged; the outline is the network's own mask (no EfficientTAM: it made the masks worse, 31/10).

  YoloHands(weights)(bgr, depth, palm_px, palm_z, fx, keep=False, nearest=False) -> (observed, obj | None)
  obj = {'mask': full-image bool, 'hand': full-image bool, 'score': float}

Hand: the one whose box contains the palm pixel (D405, nearest: the box nearest the palm within NEAR_HAND_PX); its object: the
held_object instance overlapping the hand mask dilated by ~1 cm (a held object touches the hand), the largest overlap, kept if the
hand is 'holding' or the object score is >= OBJ_CONF. Benchmarks (3050 laptop, full pipeline, user's contours): validation bag
28/58 objects with IoU > 0.5 against 14/58 for Hands23, bag palmo (never seen) 40/58 against 27/58; 15-19 ms against ~100 ms with
the outline. weights: the .pt, or a TensorRT .engine exported on the machine that runs it (ultralytics export format=engine).
Needs ultralytics==8.4.192 (pip install --no-deps, in the Python the grasp node runs in)."""

import os
import types

import cv2
import numpy as np

from franka_experiments.nodes import grasp as G

HAND_FREE, HAND_HOLDING, HELD = 0, 1, 2
TOUCH_PX = 15  # hand mask dilation to find the object it holds
OBJ_CONF = float(os.environ.get('HANDOVER_OBJ_CONF', '0.5'))  # a hand not called "holding" still gets the object touching it when the model is this sure of the object
# 7/12/2026: HANDOVER_OBJ_CONF=0.3 (H2R bench, mask=realac: the active-hand rule at 0.3 finds the object in 92 % of the user's 50
# lab frames instead of 88 %, the same IoU, no false alarm accepted; kept for both evaluators on mean and worst case). Default 0.5.


class YoloHands:
    def __init__(self, weights, imgsz=640, conf=0.3):
        from ultralytics import YOLO
        self.model, self.imgsz, self.conf = YOLO(weights, task='segment'), imgsz, conf
        self.predictor = types.SimpleNamespace(calls=0)  # forwards, as the node's counters
        dummy = np.zeros((480, 480, 3), np.uint8)
        for _ in range(3):  # CUDA / TensorRT set-up now, not on the first hand
            self.infer(dummy)

    def infer(self, bgr):
        """(classes, boxes xyxy, masks bool in the image size, scores)"""
        self.predictor.calls += 1
        r = self.model(bgr, imgsz=self.imgsz, conf=self.conf, half=True, retina_masks=True, verbose=False)[0]
        if r.masks is None or not len(r.boxes):
            return np.zeros(0, int), np.zeros((0, 4)), np.zeros((0,) + bgr.shape[:2], bool), np.zeros(0)
        return (r.boxes.cls.cpu().numpy().astype(int), r.boxes.xyxy.cpu().numpy(),
                r.masks.data.cpu().numpy() > 0.5, r.boxes.conf.cpu().numpy())

    def __call__(self, bgr, depth, palm_px, palm_z, fx, keep=False, nearest=False):
        h, w = depth.shape
        r = int(G.CROP_M * fx / palm_z)
        x0, y0 = max(0, int(palm_px[0]) - r), max(0, int(palm_px[1]) - r)
        x1, y1 = min(w, int(palm_px[0]) + r), min(h, int(palm_px[1]) + r)
        if x1 - x0 < 32 or y1 - y0 < 32:
            return False, None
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
        if cls[i] != HAND_HOLDING and score[o] < OBJ_CONF:  # the model often calls a hand with a small object 'free' (29/10: 7 of 12
            return True, None                               # lab frames); a confident object touching the active hand counts
        # the gates of Hands23._detect: not much larger than the hand, mostly near the palm depth, not a speck
        size = lambda b: max(b[2] - b[0], b[3] - b[1])
        obj, hand = full(masks[o]), full(masks[i])
        if size(box[o]) > G.MAX_OBJ_HAND * size(box[i]) or obj.sum() < 20:
            return True, None
        z = depth[obj]
        z = z[z > 0.1]
        if z.size and np.mean(np.abs(z - palm_z) < G.DEPTH_BAND_M) < G.MIN_IN_BAND:
            return True, None
        return True, {'mask': obj, 'hand': hand, 'score': float(score[o])}
