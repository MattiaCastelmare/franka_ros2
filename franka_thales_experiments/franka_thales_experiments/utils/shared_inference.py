"""One YOLO inference on the D455 image shared by object_in_hand and its D455 part (28/11/2026, the user: "not two YOLO on the
same camera, without making it worse").

An inference is run on one crop of the image; SharedInference keeps it with that crop's place in the image, and gives it back
as if it had been run on another crop (box and masks moved and scaled), so that each logic receives the detections in the
coordinates of its own crop and applies its own rules unchanged. Pixels of the other crop outside the inferred one have no
detection."""
import cv2
import numpy as np


class SharedInference:
    """cls, box (xyxy), masks (bool) and score of an inference run on the image region rect = (x0, y0, x1, y1), resized to
    size = (w, h) before the network (size = the rect's own size when the crop was not resized)."""

    def __init__(self, stamp, cls, box, masks, score, rect, size):
        self.stamp, self.cls, self.box, self.masks, self.score = stamp, cls, np.asarray(box, float), masks, score
        self.rect, self.size = tuple(int(v) for v in rect), (int(size[0]), int(size[1]))

    def _scale(self, rect, size):
        x0, y0, x1, y1 = rect
        return size[0] / max(x1 - x0, 1), size[1] / max(y1 - y0, 1)

    def as_crop(self, rect, size, conf=0.0):
        """(cls, box, masks, score) as an inference on rect resized to size, with score >= conf."""
        keep = self.score >= conf
        cls, box, masks, score = self.cls[keep], self.box[keep], self.masks[keep], self.score[keep]
        if tuple(int(v) for v in rect) == self.rect and (int(size[0]), int(size[1])) == self.size:
            return cls, box, masks, score   # the very crop that was inferred: nothing to move
        sx0, sy0 = self._scale(self.rect, self.size)
        sx1, sy1 = self._scale(rect, size)
        # source crop pixel -> image pixel -> destination crop pixel: d = (s / s0 + r0 - r1) * s1
        ax, ay = sx1 / sx0, sy1 / sy0
        bx, by = (self.rect[0] - rect[0]) * sx1, (self.rect[1] - rect[1]) * sy1
        out_box = np.column_stack([box[:, 0] * ax + bx, box[:, 1] * ay + by, box[:, 2] * ax + bx, box[:, 3] * ay + by]) \
            if len(box) else np.zeros((0, 4))
        w, h = size
        if len(masks):
            M = np.array([[ax, 0.0, bx], [0.0, ay, by]], np.float32)
            out_masks = np.stack([cv2.warpAffine(m.astype(np.uint8), M, (w, h), flags=cv2.INTER_NEAREST, borderValue=0) > 0
                                  for m in masks])
        else:
            out_masks = np.zeros((0, h, w), bool)
        return cls, out_box, out_masks, score
