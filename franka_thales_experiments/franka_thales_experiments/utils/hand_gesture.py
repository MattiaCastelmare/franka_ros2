"""Thumb up / fist / open hand from the 21 hand landmarks (11/11/2026, the user: gestures on the hands the tracker already follows).
The user (11/11 evening): THUMB UP = start, FIST = stop. gesture() is what the tracker publishes:
  'thumbs_up': the four fingers curled and the thumb stretched and pointing up (within THUMB_DEG), its tip over the knuckles: the
               hand is usually sideways, so no "raised" test here, the upward thumb is the deliberate sign;
  'fist':      the four fingers curled, the thumb not up, the hand raised (wrist -> knuckles up);
  'open':      reported only (raised, fingers stretched).

Per finger (index, middle, ring, little) the ratio tip-wrist / knuckle-wrist in the image: ~1.8-2.0 stretched, ~0.8-1.2 curled.
  'open': the four fingers over OPEN_RATIO; 'fist': at least three under FIST_RATIO and none over OPEN_RATIO; else None.
The user (11/11): a gesture counts only with the hand RAISED, fingers up: raised() asks the wrist -> middle knuckle direction within
RAISED_DEG of the image's up (and the forearm, elbow -> wrist, within FOREARM_DEG when the body pose gives it). A hand that holds
or offers an object is horizontal and gives nothing.
A hand pointing at the camera is foreshortened and gives None or a false fist: the thresholds are NOT yet tried on the bags or in
the lab. GestureFilter: a gesture counts after hold_s without a change, and is given once. No ROS here (test/test_hand_gesture.py).
"""
import math

FINGERS = ((8, 5), (12, 9), (16, 13), (20, 17))  # (tip, knuckle)
OPEN_RATIO, FIST_RATIO = 1.6, 1.3
RAISED_DEG, FOREARM_DEG = 30.0, 40.0
THUMB_DEG, THUMB_RATIO = 35.0, 1.3
THUMB_CLEAR, FIST_SIDE_DEG = 0.25, 45.0


def _up_angle(dx, dy):
    """Angle [deg] between an image vector and the image's up (y grows downwards)."""
    return math.degrees(math.atan2(abs(dx), -dy))


def raised(landmarks, shape=None, elbow=None, wrist=None):
    """True when the hand points up in the image (and the forearm too, if elbow and wrist (x, y) of the body pose are given)."""
    if landmarks is None or len(landmarks) < 21:
        return False
    h, w = (shape[0], shape[1]) if shape is not None else (1.0, 1.0)
    if _up_angle((landmarks[9].x - landmarks[0].x) * w, (landmarks[9].y - landmarks[0].y) * h) > RAISED_DEG:
        return False
    if elbow is not None and wrist is not None:
        return _up_angle((wrist[0] - elbow[0]) * w, (wrist[1] - elbow[1]) * h) <= FOREARM_DEG
    return True


def classify(landmarks, shape=None):
    """landmarks: 21 points with .x .y (image-normalised; shape (h, w) undoes the aspect ratio). 'fist' | 'open' | None."""
    if landmarks is None or len(landmarks) < 21:
        return None
    h, w = (shape[0], shape[1]) if shape is not None else (1.0, 1.0)
    d = lambda a, b: math.hypot((landmarks[a].x - landmarks[b].x) * w, (landmarks[a].y - landmarks[b].y) * h)
    ratios = []
    for tip, knuckle in FINGERS:
        base = d(knuckle, 0)
        if base <= 1e-9:
            return None
        ratios.append(d(tip, 0) / base)
    if min(ratios) > OPEN_RATIO:
        return 'open'
    if sum(r < FIST_RATIO for r in ratios) >= 3 and max(ratios) <= OPEN_RATIO:
        return 'fist'
    return None


def thumb_up(landmarks, shape=None):
    """A thumb up: the thumb stretched (tip-to-wrist over THUMB_RATIO x its knuckle-to-wrist) and pointing up within THUMB_DEG,
    its tip clearly over every other point of the hand (THUMB_CLEAR x palm width), and the fist sideways (wrist -> middle knuckle
    at least FIST_SIDE_DEG from the vertical). 11/11 webcam, the user: a raised fist with the thumb outside was read as a thumb up:
    there the fist itself points up and the thumb lies along the fingers."""
    h, w = (shape[0], shape[1]) if shape is not None else (1.0, 1.0)
    d = lambda a, b: math.hypot((landmarks[a].x - landmarks[b].x) * w, (landmarks[a].y - landmarks[b].y) * h)
    if d(2, 0) <= 1e-9 or d(4, 0) / d(2, 0) < THUMB_RATIO:
        return False
    if _up_angle((landmarks[4].x - landmarks[2].x) * w, (landmarks[4].y - landmarks[2].y) * h) > THUMB_DEG:
        return False
    if _up_angle((landmarks[9].x - landmarks[0].x) * w, (landmarks[9].y - landmarks[0].y) * h) < FIST_SIDE_DEG:
        return False
    top_others = min(landmarks[k].y for k in range(5, 21)) * h
    return landmarks[4].y * h < top_others - THUMB_CLEAR * d(5, 17)


def curled(landmarks, shape=None):
    """The four fingers bent (tip nearer the wrist than FIST_RATIO x their knuckle). Measured from the palm centre for a hand
    seen sideways, where the wrist-based ratio is foreshortened."""
    h, w = (shape[0], shape[1]) if shape is not None else (1.0, 1.0)
    d = lambda a, b: math.hypot((landmarks[a].x - landmarks[b].x) * w, (landmarks[a].y - landmarks[b].y) * h)
    span = d(5, 17)  # palm width: the scale that does not shrink when the hand turns sideways
    if span <= 1e-9:
        return False
    return all(d(tip, knuckle) < 0.9 * span for tip, knuckle in FINGERS)


def gesture(landmarks, shape=None, elbow=None, wrist=None):
    """'thumbs_up' | 'fist' | 'open' | None (see the module docstring)."""
    if landmarks is None or len(landmarks) < 21:
        return None
    if curled(landmarks, shape) and thumb_up(landmarks, shape):
        return 'thumbs_up'
    if not raised(landmarks, shape, elbow, wrist):
        return None
    label = classify(landmarks, shape)
    if label == 'fist' and thumb_up(landmarks, shape):
        return None
    return label


class GestureFilter:
    """update(label, now) -> a label once, when it is the label of at least share of the frames of the last hold_s (11/11 webcam,
    the user: "it does not always recognise well": with a single wrong frame resetting the hold, a thumb up flickering for one frame
    into a fist started counting again and the command came late or never). The same gesture is given again only after it has
    dropped under rearm of the frames (the hand opened or went away)."""

    # 11/11 webcam, the user: "sometimes it swaps the fist with start". A stop must never come out as a start: a thumb up is given
    # only with almost no fist frames in the window, and the fist needs a smaller share than the other gestures
    SHARE = {'fist': 0.5, 'thumbs_up': 0.8}
    VETO = {'thumbs_up': ('fist', 0.25)}  # no thumb up while the fist is over a quarter of the frames

    def __init__(self, hold_s=0.8, gap_s=0.5, share=0.7, rearm=0.3):
        from collections import deque
        self.hold_s, self.gap_s, self.share, self.rearm = hold_s, gap_s, share, rearm
        self.frames, self.last_t, self.given, self.start_t = deque(), -1e9, None, 0.0

    def update(self, label, now):
        if now - self.last_t > self.gap_s:  # the hand was not seen for a while: start again
            self.frames.clear()
            self.given, self.start_t = None, now
        self.last_t = now
        self.frames.append((now, label))
        while self.frames and now - self.frames[0][0] > self.hold_s:
            self.frames.popleft()
        labels = [x for _, x in self.frames]
        if self.given is not None and labels.count(self.given) < self.rearm * len(labels):
            self.given = None
        # not hold_s of frames yet (11/11: was the span of the window, which at 10 fps never reached 0.9 hold_s: no command ever)
        if now - self.start_t < self.hold_s:
            return None
        best = max(set(labels) - {None}, key=labels.count, default=None)
        if labels.count('fist') >= self.SHARE['fist'] * len(labels):
            best = 'fist'  # stop first
        veto = self.VETO.get(best)
        if veto is not None and labels.count(veto[0]) > veto[1] * len(labels):
            return None
        if best is not None and best != self.given and labels.count(best) >= self.SHARE.get(best, self.share) * len(labels):
            self.given = best
            return best
        return None
