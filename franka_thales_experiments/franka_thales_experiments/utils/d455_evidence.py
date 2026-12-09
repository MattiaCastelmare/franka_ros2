"""Object in the hand from the fixed D455 (7/11 night): where the D405 does not see the hand (arm at HOME, hand out of its image) the
D455 does. Per frame (detect): YOLO hand_free / hand_holding / held_object on a crop around the D455 palm; the hand whose mask is
nearest the palm pixel, its class, and the held_object touching that hand. Over frames (D455Evidence): an object is in the hand when
it is seen with a holding hand in most of the last frames AND, if the palm moved, the object moved with it. The user's notes on the
7/11 videos: a hand over an object lying on the table (185340 at 24 s), the hand on the teach pendant (185340 at 22 s) and a hand
walking to the table (191456 at 53 s) had started the arm; a single frame of "object near the palm in the image" did that."""
import cv2
import numpy as np

HAND_FREE, HAND_HOLDING, HELD = 0, 1, 2
NEAR_HAND_PX = 40     # hand mask within this of the palm pixel (full D455 image, 1280x720)
TOUCH_PX = 15  # in the crop as given to the network
CROP = (640, 480)


def _nz(mask, box, pad=2):
    """np.nonzero(mask), computed inside the detection's box (+pad px) when the whole mask lies there (YOLO masks are cut to their
    box): the same arrays, in the same order, ~10x faster than over the 640x480 crop (28/11). Falls back to the whole mask."""
    if box is not None:
        h, w = mask.shape
        x0, y0 = max(0, int(box[0]) - pad), max(0, int(box[1]) - pad)
        x1, y1 = min(w, int(np.ceil(box[2])) + pad + 1), min(h, int(np.ceil(box[3])) + pad + 1)
        if x1 > x0 and y1 > y0:
            sub = mask[y0:y1, x0:x1]
            n = np.count_nonzero(sub)
            if n == np.count_nonzero(mask):
                v, u = np.nonzero(sub)
                return v + y0, u + x0
    return np.nonzero(mask)


def _dilate(mask, box, k):
    """cv2.dilate(mask, k x k ones) > 0, computed on the box grown by the kernel (the dilation of a mask inside its box cannot reach
    farther): the same mask as over the whole crop, several times faster (28/11). Falls back to the whole mask."""
    h, w = mask.shape
    if box is None:
        return cv2.dilate(mask.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    r = k // 2 + 3
    x0, y0 = max(0, int(box[0]) - r), max(0, int(box[1]) - r)
    x1, y1 = min(w, int(np.ceil(box[2])) + r + 1), min(h, int(np.ceil(box[3])) + r + 1)
    if x1 <= x0 or y1 <= y0 or np.count_nonzero(mask[y0:y1, x0:x1]) != np.count_nonzero(mask):
        return cv2.dilate(mask.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    out = np.zeros_like(mask, dtype=bool)
    out[y0:y1, x0:x1] = cv2.dilate(mask[y0:y1, x0:x1].astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    return out


def detect(yolo, bgr, palm_px, conf=0.25, zoom=2.0, exclude=None, exclude_frac=0.3, depth=None, info=None, pre=None):
    """(hand class or -1, hand score, hand distance px, object touching it 0/1, object u, object v, object score) on the full D455 image.
    zoom: a crop zoom times smaller, enlarged to CROP (the hand is ~60 px wide in the D455 at 1 m). 185340, labelled frames: zoom 1 -> 2 the object
    in a holding hand 7 -> 50 % of the held frames, 6 -> 7 % of the others; with D455Evidence 4 -> 39 % and 0.9 -> 0 %. Zoom 3: 38 %."""
    H, W = bgr.shape[:2]
    u, v = palm_px
    # 14/11 (D455 at 848x480 for 60 fps): the same crop in the scene at any resolution, the numbers above are for 1280x720
    near_px = NEAR_HAND_PX * zoom  # in the crop
    zoom = zoom * 1280.0 / W if W != 1280 else zoom
    cw, ch = int(CROP[0] / zoom), int(CROP[1] / zoom)
    x0, y0 = int(np.clip(u - cw / 2, 0, W - cw)), int(np.clip(v - ch / 2, 0, H - ch))
    if pre is not None:   # 28/11: an inference already run on this image (utils/shared_inference.py), in this crop's coordinates
        cls, box, masks, score = pre((x0, y0, x0 + cw, y0 + ch), CROP, conf)
    else:
        crop = np.ascontiguousarray(cv2.resize(bgr[y0:y0 + ch, x0:x0 + cw], CROP, interpolation=cv2.INTER_LINEAR) if zoom != 1.0 else bgr[y0:y0 + ch, x0:x0 + cw])
        cls, box, masks, score = yolo.infer(crop, conf)
    pu, pv = (u - x0) * zoom, (v - y0) * zoom
    # 13/11 lab (lab_voice_20261113_162303, two false starts): the robot's gripper painted grey in the image was itself detected as a held
    # object (0.51-0.71, touching the hand). The image stays as it is; an "object" lying more than exclude_frac inside the gripper region
    # (exclude: full-image bool mask) is the robot's own, not the person's
    if exclude is not None and len(cls):
        ex = exclude[y0:y0 + ch, x0:x0 + cw].astype(np.uint8)
        ex = cv2.resize(ex, CROP, interpolation=cv2.INTER_NEAREST) > 0 if zoom != 1.0 else ex > 0
        if ex.any():
            keep = np.ones(len(cls), bool)
            for j in np.flatnonzero(cls == HELD):
                a = int(masks[j].sum())
                if a and (masks[j] & ex).sum() > exclude_frac * a:
                    keep[j] = False
            cls, masks, score = cls[keep], masks[keep], score[keep]
            box = None if box is None else np.asarray(box)[keep]
    bx = (lambda i: None) if box is None else (lambda i, b=np.asarray(box): b[i])   # 28/11: the box of detection i, if given
    best, bd = -1, np.inf
    for i in np.flatnonzero(cls != HELD):
        vs, us = _nz(masks[i], bx(i))
        if len(us):
            d = float(np.min(np.hypot(us[::3] - pu, vs[::3] - pv)))
            if d < bd:
                best, bd = i, d
    if best < 0 or bd > near_px:
        return -1, 0.0, bd / zoom, 0, np.nan, np.nan, 0.0
    if info is not None and depth is not None and info.get('blob_on'):   # offline only (d455_depth_eval.py): it did not separate, see below
        info.update(hand_depth_blob(depth, masks[best], x0, y0, zoom))
    near = _dilate(masks[best], bx(best), TOUCH_PX)
    objs = [(int((masks[j] & near).sum()), j) for j in np.flatnonzero(cls == HELD)]
    objs = [o for o in objs if o[0] > 0]
    if not objs:
        return int(cls[best]), float(score[best]), bd / zoom, 0, np.nan, np.nan, 0.0
    j = max(objs)[1]
    vs, us = _nz(masks[j], bx(j))
    out = (int(cls[best]), float(score[best]), bd / zoom, 1, float(us.mean() / zoom + x0), float(vs.mean() / zoom + y0), float(score[j]))
    if info is not None:   # 19/11: the object's outline in full-image pixels (the D455 view draws it, lab_views.py)
        cs, _ = cv2.findContours(masks[j].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        info['contours'] = [np.round(c[:, 0, :] / zoom + [x0, y0]).astype(int) for c in cs if len(c) >= 3]
    if depth is None:
        return out
    # 19/11 (124601 at 38 s, the user: "the depth should play the main role, my hand and the objects it usually sees are far apart"): the open
    # hand held over the objects lying on the cabinet, the object "touching" the hand in the image only. The D455 depth (aligned, metres)
    # of the object and of the hand: (object - hand) of the whole masks' medians and where the masks touch, appended (nan if not measurable)
    def zmed(mask, b=None):
        v_, u_ = _nz(mask, b)
        if len(u_) < 10:
            return np.nan
        z = depth[np.clip((v_ / zoom + y0).astype(int), 0, H - 1), np.clip((u_ / zoom + x0).astype(int), 0, W - 1)]
        z = z[(z > 0.2) & (z < 4.0)]
        return float(np.median(z)) if z.size >= 10 else np.nan
    near_o = _dilate(masks[j], bx(j), 2 * TOUCH_PX + 1)
    dz_all = zmed(masks[j], bx(j)) - zmed(masks[best], bx(best))
    dz_touch = zmed(masks[j] & near, bx(j)) - zmed(masks[best] & near_o, bx(best))
    return out + (dz_all, dz_touch)


def hand_depth_blob(depth, hand_crop, x0, y0, zoom, grow=0.3, front=0.10, back=0.03):
    """22/11/2026 (the user: "fewer looks for nothing: filters on the D455, and depth as a filter"), class-agnostic: something AT the
    hand that is not the hand. Around the hand mask (its box grown by grow), the pixels outside the mask (dilated 3 px) whose D455 depth
    lies from front m nearer to back m farther than the hand's median depth, over the hand's area: 'blob'. An open empty palm held out has
    the body 30-50 cm behind it and nothing at its depth; a held object sits on the palm or in front of it. 'zh' the hand depth (m).
    MEASURED (d455_depth_eval.py, 3 bags with D455 depth, frames called hand_holding >= 0.8): blob p10/50/90 0.40/0.70/1.14 holding,
    0.37/0.68/1.06 empty: at 1-2 m the D455 sees the forearm and the wrist at the hand's depth too, it does not tell them apart. Not used
    by the node; kept for the record and for a closer camera."""
    H, W = depth.shape[:2]
    vs, us = np.nonzero(hand_crop)
    if len(us) < 20:
        return {'blob': np.nan, 'zh': np.nan}

    def z_at(v_, u_):
        return depth[np.clip((v_ / zoom + y0).astype(int), 0, H - 1), np.clip((u_ / zoom + x0).astype(int), 0, W - 1)]
    zh_all = z_at(vs, us)
    zh_all = zh_all[(zh_all > 0.2) & (zh_all < 4.0)]
    if zh_all.size < 20:
        return {'blob': np.nan, 'zh': np.nan}
    zh = float(np.median(zh_all))
    gu, gv = grow * (us.max() - us.min() + 1), grow * (vs.max() - vs.min() + 1)
    u0, u1 = int(max(0, us.min() - gu)), int(min(hand_crop.shape[1], us.max() + gu + 1))
    v0, v1 = int(max(0, vs.min() - gv)), int(min(hand_crop.shape[0], vs.max() + gv + 1))
    hand_d = cv2.dilate(hand_crop.astype(np.uint8), np.ones((7, 7), np.uint8))[v0:v1, u0:u1] > 0
    vv, uu = np.mgrid[v0:v1, u0:u1]
    z = z_at(vv[~hand_d][::2], uu[~hand_d][::2])   # every other pixel: the crop is zoomed, neighbours read the same depth pixel
    n = int(((z > zh - front) & (z < zh + back) & (z > 0.2)).sum()) * 2
    return {'blob': n / float(len(us)), 'zh': zh}


def hand_extent_3d(depth, K, R_cb, t_cb, palm, along_dir, radius=0.15, wrist_cut=0.03, step=2, area_only=False):
    """22/11/2026 (the user: "how can my hand have the depth of the background? work on the depth"): what is AT the hand, in metres, with
    the forearm cut off. The D455 depth around the tracked palm (base frame), back-projected to 3D; kept the points within radius of the
    palm and NOT on the wrist side (along the palm's wrist->fingers axis more than wrist_cut behind the palm centre: forearm, sleeve).
    Returns, in cm^2 of surface seen by the camera: 'area' of all those points, 'beyond' of those past the fingertips (> 0.10 m along the
    axis) or wider than a hand (> 0.06 m across it), 'front' of those over 0.03 m nearer to the camera than the palm (an object held up in
    front of the palm). An empty hand is ~100-150 cm^2 of palm and fingers; an object adds surface around and in front of it.
    depth: aligned metres; K: fx, fy, cx, cy; R_cb, t_cb: camera -> base; palm, along_dir: base frame (hand_state)."""
    fx, fy, cx, cy = K
    pc = R_cb.T @ (np.asarray(palm, float) - t_cb)
    if pc[2] <= 0.2:
        return None
    H, W = depth.shape[:2]
    u0, v0 = fx * pc[0] / pc[2] + cx, fy * pc[1] / pc[2] + cy
    r = int(fx * radius / pc[2]) + 2
    us, vs = np.meshgrid(np.arange(max(0, int(u0) - r), min(W, int(u0) + r + 1), step),
                         np.arange(max(0, int(v0) - r), min(H, int(v0) + r + 1), step))
    if us.size == 0:
        return None
    z = depth[vs, us]
    ok = (z > 0.2) & (z < 4.0)
    us, vs, z = us[ok], vs[ok], z[ok]
    cam = np.stack([(us - cx) * z / fx, (vs - cy) * z / fy, z], axis=1)
    d = cam @ R_cb.T + t_cb - np.asarray(palm, float)
    a = np.asarray(along_dir, float)
    a = a / max(np.linalg.norm(a), 1e-9)
    along = d @ a
    keep = (np.linalg.norm(d, axis=1) <= radius) & (along >= -wrist_cut)
    px_area = (z / fx) * (z / fy) * step * step * 1e4   # cm^2 per sample
    if area_only:   # 28/11: the D455 part reads only the area (the other sums cost as much again)
        return {'area': float(px_area[keep].sum())}
    across = np.linalg.norm(d - np.outer(along, a), axis=1)
    toward = (pc[2] - cam[:, 2])                          # nearer to the camera than the palm (m)
    return {'area': float(px_area[keep].sum()),
            'beyond': float(px_area[keep & ((along > 0.10) | (across > 0.06))].sum()),
            'front': float(px_area[keep & (toward > 0.03)].sum()),
            'cut': float(px_area[(np.linalg.norm(d, axis=1) <= radius) & (along < -wrist_cut)].sum())}   # the wrist side left out (check of the axis)


class D455Evidence:
    """Per-frame detections -> object in the hand or not. Persistence: positive in min_pos of the last window frames. Co-motion: over
    motion_s, a palm that moved more than move_px with an object that did not follow (more than ratio of the palm motion apart) is a
    hand passing over an object, not holding it: no evidence for veto_s."""

    def __init__(self, window=6, min_pos=4, motion_s=0.6, move_px=20.0, ratio=0.5, veto_s=0.6, hand_score=0.35, obj_score=0.5,
                 free_window=4, min_free=2, free_score=0.5, holding_alone=None, need_object=True):
        self.window, self.min_pos, self.motion_s, self.move_px, self.ratio, self.veto_s = window, min_pos, motion_s, move_px, ratio, veto_s
        self.hand_score, self.obj_score = hand_score, obj_score
        # 13/11 lab (lab_voice_20261113_150833, the user: "it saw an object in my hand with nothing in it, it followed my empty hand: absolutely
        # not"): the saved crops of every positive: the EMPTY OPEN PALM held out, palm up, is class hand_holding at 0.56-0.84 with nothing
        # touching it, and the 12/11 rule "a confident holding hand is evidence by itself" made it "object in the hand". The others: objects ON
        # THE CABINET behind the hand (tape, pendant) touching its mask at object score 0.26-0.34, with hand_holding >= 0.35. The objects
        # really held: 0.52-0.89. Now an object mask touching the hand at >= obj_score is needed (need_object), the hand class alone never
        self.holding_alone, self.need_object = holding_alone, need_object
        self.recent, self.track, self.veto_t = [], [], -1e9
        # the hand seen empty: class hand_free (score >= free_score) with nothing touching it, in min_free of the last free_window frames. 6/11 bags, labelled:
        # 0-1 % of the held frames, 13-22 % of those in the 3 s after a release (the D405 near the object still said "held" for 1.3 s there)
        self.free_window, self.min_free, self.free_score, self.free = free_window, min_free, free_score, []
        self.empty = self.held = False

    # 12/11 lab bag (banana offered at ~2.3 m from the D455, every 3rd frame offline): the class 'hand_holding' at >= 0.5 was 0 % of the frames
    # without an object (427) and 81-83 % of those with the banana (460); the touch rule alone 35-40 % (the banana is small and uncertain at that
    # distance). A confident holding hand is evidence by itself
    HOLDING_ALONE = 0.5

    def positive(self, det):
        hc, hs, hd, touch, ou, ov, os_ = det[:7]
        if self.holding_alone is not None and hc == HAND_HOLDING and hs >= self.holding_alone:
            return True
        if self.need_object:
            return bool(touch) and os_ >= self.obj_score
        return bool(touch) and ((hc == HAND_HOLDING and hs >= self.hand_score) or os_ >= self.obj_score)

    def update(self, t, palm_px, det):
        """True if the object is in the hand now."""
        pos = self.positive(det)
        self.recent = (self.recent + [pos])[-self.window:]
        self.free = (self.free + [bool(det[0] == HAND_FREE and det[1] >= self.free_score and not det[3])])[-self.free_window:]
        if pos and np.isfinite(det[4]) and np.isfinite(det[5]):  # co-motion only with an object position
            self.track.append((t, np.asarray(palm_px, float), np.array(det[4:6], float)))
        self.track = [x for x in self.track if t - x[0] <= self.motion_s]
        if len(self.track) >= 3:
            dp = self.track[-1][1] - self.track[0][1]
            do = self.track[-1][2] - self.track[0][2]
            if np.linalg.norm(dp) > self.move_px and np.linalg.norm(do - dp) > self.ratio * np.linalg.norm(dp):
                self.veto_t = t
        held = sum(self.recent) >= self.min_pos and t - self.veto_t > self.veto_s
        self.empty = not held and sum(self.free) >= self.min_free
        self.held = held
        return held

    def status(self):
        """As /handover/d405_hold: 1 held, 2 empty hand, 0 nothing to say (call after update)."""
        return 1 if self.held else 2 if self.empty else 0
