"""11/12/2026 (the user: "I gave you labels that say how to grasp in general; it is not hard to find rules that take the object as I
labelled"). A grasp from geometry only, no network: the object's points, the giver's hand (points with a radius), the robot's base
at the origin.

Read off the user's 37 grasps (annotazioni/prese_per_forma_2026-12-11):
  closing    across the object, on a side that fits the gripper, never along its long side
  approach   an object standing up: from the side; otherwise from above when it can be; from the side when from above the side is too wide (a plate, a case: the fingers then close
             on the thickness) or the hand is in the way
  long       square to the object's own axis, whatever its slope
  container  on the rim, straight down the opening, one finger in and one out
  corner     only when nothing else fits: better than another offer
  place      near the middle, moved along the object to the part the hand leaves free
  depth      the TCP ~2 cm under the surface met first, or at the middle of a thinner object
Every candidate (approach x closing side x place along the object) must fit the opening and stay clear of the hand, also while
coming in (12 cm straight back); the cheapest one wins: cost = tilt from the vertical + width + distance from the middle + closeness
to the hand. W from 4170 grasps of the 62 labelling scenes judged in the bench's physics (held, no hand contact, no push >= 30 N) and
the user's 37: what separates the good ones is the clearance from the hand; tara.py, 11/12."""
import numpy as np

Z = np.array([0.0, 0.0, 1.0])
MAX_OPEN = 0.076                       # the widest side taken: 8 cm less 2 mm a side
FINGER = (0.0105, 0.0095, 0.0275)
# Defaults for offline geometry tests. The grasp node uses the active calibration.
CAMERA = (0.059, -0.002, -0.054)
CAMERA_HALF = (0.021, 0.021, 0.0115)


# The Franka Hand's body (centre, half sizes) in the TCP frame. 22/12/2026 (twin, the lab's offers: 7 of 22 trials held the object
# but the closed gripper's body pressed the giver's thumb or middle finger, 95-728 N, 2-4 mm from the visible skin): the hand's own
# mesh (franka_description hand, the twin's collision geometry) reaches 3.74 cm from the TCP and 3.16 cm across, not 4.5 and 3.0:
# the rules saw 7.6 mm of room under the body that is not there. HAND_BODY_MESH is that extent (the grasp node's rules_body_mesh)
HAND_BODY_OLD = ((0.0, 0.0, -0.0725), (0.03, 0.10, 0.0275))
HAND_BODY_MESH = ((0.0, -0.0018, -0.0687), (0.0316, 0.1022, 0.0313))
HAND_BODY = HAND_BODY_OLD


def boxes(opening):
    """The gripper in the TCP frame (x, y closing, z approach) with the fingers that far apart: hand, fingers, D405."""
    f = 0.5 * opening + FINGER[1]
    return (HAND_BODY, ((0.0, f, -0.0175), FINGER), ((0.0, -f, -0.0175), FINGER),
            (CAMERA, CAMERA_HALF))


BACK = (0.0, 0.03, 0.06, 0.12)
W = dict(tilt=0.7, hand=1.0, middle=0.5, width=0.2, shallow=0.4, thin=0.5, corner=1.0, wide=0.7, turn=0.5)   # middle 0.2 -> 0.5: the box taken 2.4 cm off slipped
HAND_MIN, HAND_FAR = 0.002, 0.010      # never nearer to the hand than this; from here on it costs nothing
WIDE_NEEDS_THIN = 0.0                  # 12/12: > 0 (the grasp node's rules_wide_thin): 'wide' only for objects with a side under this
HAND_PREFER = 0.008                    # 12/12: grasps at least this far from the hand first, when there are any (ranked)
SHOULDER, REACH_BACK, REACH = np.array([0.0, 0.0, 0.333]), 0.33, 0.78   # the FR3 gets to the grasp and to its pregrasp when the
# point REACH_BACK behind the TCP is within REACH of the shoulder: right on 98 % of 4853 grasps against the IK (env2.reach_manip)
PREOPEN = 0.020                        # the fingers come in this much wider than the object (8 cm at most)
TILTS, AZIMUTHS = (0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0), np.arange(0.0, 360.0, 30.0)


def box_axes(P):
    """The directions of the smallest box around the object, long to short (a square plate too: its sides, never its diagonals)."""
    C = P - P.mean(0)
    A = np.linalg.svd(C, full_matrices=False)[2]
    for _ in range(3):                       # turn about each axis in turn to the smallest rectangle
        for k in range(3):
            u, v = A[(k + 1) % 3], A[(k + 2) % 3]
            pu, pv = C @ u, C @ v
            t = np.radians(np.arange(0.0, 90.0, 3.0))
            c, s_ = np.cos(t)[:, None], np.sin(t)[:, None]
            i = int((np.ptp(c * pu + s_ * pv, axis=1) * np.ptp(-s_ * pu + c * pv, axis=1)).argmin())
            A[(k + 1) % 3], A[(k + 2) % 3] = np.cos(t[i]) * u + np.sin(t[i]) * v, -np.sin(t[i]) * u + np.cos(t[i]) * v
    return A[np.argsort([-np.ptp(C @ x) for x in A])]


def thin_side(P, thick=0.032, ratio=1.8, faces=0.5, near=0.004):
    """The direction across a thin flat object (a deck of cards, a phone), or None: its two other sides at least `ratio` times the thin one, and most
    of the points within `near` of its two faces (the half of a ball that a camera sees is short that way too, but has no faces)."""
    P = np.asarray(P, float)
    if len(P) < 60:
        return None
    A = box_axes(P)
    L = (P - P.mean(0)) @ A.T
    lo, hi = np.percentile(L, 2, axis=0), np.percentile(L, 98, axis=0)
    e = hi - lo
    k = int(np.argmin(e))
    if e[k] > thick or np.delete(e, k).min() < ratio * e[k]:
        return None
    return A[k] if np.mean(np.minimum(L[:, k] - lo[k], hi[k] - L[:, k]) < near) >= faces else None


def same_side(R, thin, n_rules, most=35.):
    """Which grasps may go out on a thin flat object: the rules' own (the first n_rules), and of the others those that close across it within `most`
    deg, as the rules do. All of them when no rule grasp closes across it (the object lies flat, taken by its other side)."""
    along = np.abs(np.asarray(R)[:, :, 1] @ thin) >= np.cos(np.radians(most))
    ok = np.ones(len(along), bool)
    if along[:n_rules].any():
        ok[n_rules:] = along[n_rules:]
    return ok


def _box_gaps(local, center, half, offsets):
    """Signed gaps along the box axes at the closest sampled approach offset.

    In the gripper frame a straight approach changes only z. Both the signed
    box distance and the maximum axis gap are monotone in the z gap, so we
    need the closest z sample for each point only once.
    """
    x, y, z = local
    dx = np.abs(x - center[0]) - half[0]
    dy = np.abs(y - center[1]) - half[1]
    z = z - center[2]
    dz = np.abs(z)
    for offset in offsets[1:]:
        np.minimum(dz, np.abs(z + offset), out=dz)
    return dx, dy, dz - half[2]


def multiview_hand(kp, palm, camera, wrist_camera, obj, skin):
    """Repair impossible D455 finger depths only where the D405 sees both surfaces.

    A landmark occluded in the D455 can have the depth of the object in
    front. Keep the 2-D measurement and look for a compact patch of skin
    behind the object on the same ray. Leave unsupported points untouched.
    All points are from the current frame, in the robot base frame.
    """
    if kp.shape != (21, 3) or not np.isfinite(kp).all() or not len(obj) or not len(skin):
        return kp
    if not all(np.isfinite(a).all() for a in (camera, wrist_camera, palm, obj, skin)):
        return kp
    # Generous upper bounds in metres for adjacent knuckles and the three
    # segments of a finger. Never fit the hand to a fixed object or posture.
    knuckles = np.arange(5, 21, 4)
    bad_knuckles = np.linalg.norm(np.diff(kp[knuckles], axis=0), axis=1) > .050
    chains = kp[1:].reshape(5, 4, 3)
    limits = np.array([.065, .050, .040])
    bad = np.linalg.norm(np.diff(chains, axis=1), axis=2) > limits
    if not (bad.any() or bad_knuckles.any()):
        return kp
    local = np.linalg.norm(skin - palm, axis=1) < .16
    if local.sum() < 10:
        return kp
    out = kp.copy()
    for i, point in enumerate(kp[1:], start=1):
        finger, joint = divmod(i - 1, 4)
        if joint == 0:
            # Keep thumb base and wrist fixed. Move a knuckle only if the
            # palm itself is inconsistent, never to fit a bad fingertip.
            if not finger or not bad_knuckles[max(0, finger - 2):finger].any():
                continue
        elif not bad[finger, joint - 1:joint + 1].any():
            continue
        # The D405 must see an object surface here. A missing depth, an
        # occluded surface or nearby skin cannot disprove a true obstacle.
        if np.count_nonzero(np.linalg.norm(obj - point, axis=1) < .010) < 4:
            continue
        delta = skin - point
        if np.any(np.linalg.norm(delta, axis=1) < .020):
            continue
        ray = point - camera
        distance = np.linalg.norm(ray)
        if distance < .10:
            continue
        ray /= distance
        delta = delta[local]
        depth = delta @ ray
        radial = np.linalg.norm(delta - depth[:, None] * ray, axis=1)
        support = depth[(radial < .015) & (depth > .025) & (depth < .16)]
        if len(support) < 4 or np.ptp(support) > .024:
            continue
        candidate = point + np.median(support) * ray
        # Both patches must be separately visible from the wrist. Reject
        # nearly collinear views even in the presence of mask bleed.
        v1, v2 = point - wrist_camera, candidate - wrist_camera
        if np.linalg.norm(np.cross(v1, v2)) < .018 * max(np.linalg.norm(v1), np.linalg.norm(v2)):
            continue
        out[i] = candidate
    # Every affected chain must be plausible, including the neighbours
    # of a corrected joint. Never carry a guessed palm into another frame.
    changed = (out != kp).any(axis=1)
    for finger in np.flatnonzero(changed[1:].reshape(5, 4).any(1)):
        start = 1 + 4 * finger
        length = np.linalg.norm(np.diff(out[start:start + 4], axis=0), axis=1)
        if np.any((length < .006) | (length > limits)):
            out[start:start + 4] = kp[start:start + 4]
    if changed[knuckles].any():
        span = np.linalg.norm(np.diff(out[knuckles], axis=0), axis=1)
        if np.any((span < .006) | (span > .050)):
            return kp
    return out if np.any(out != kp) else kp


# 22/12/2026 (twin: 120 of 120 waits 'for the thumb and palm landmarks' on fists had a fresh hand whose index and little finger do not
# tell the thumb's side): True = then both sides are swept, so the grasp must clear the opening hand whichever it is. False = no sweep
SWEEP_BOTH = False


def release_sweep(kp, normal, side=0.0):
    """Sample the space swept by the tracked fingers as the giver opens the hand.

    The palm normal and the index-to-little-finger direction distinguish both
    hands. Use the open thumb angles of the twin's hand model. No simulator
    pose, object identifier or handedness label is needed.
    """
    z = np.asarray(normal, float)
    kp = np.asarray(kp, float)
    if (kp.shape != (21, 3) or not np.isfinite(kp).all()
            or not np.isfinite(z).all() or np.linalg.norm(z) < 1e-6):
        return None
    z = z / np.linalg.norm(z)
    x = kp[9] - kp[0]
    x -= (x @ z) * z
    if np.linalg.norm(x) < 0.035:
        return None
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    span = (kp[5] - kp[17]) @ y
    if side:
        y *= side
    elif abs(span) < 0.025:
        return np.vstack([release_sweep(kp, normal, s) for s in (1., -1.)]) if SWEEP_BOTH else None
    else:
        y *= np.sign(span)
    az, el = np.radians([40., 20.])
    direction = np.cos(el) * (np.cos(az) * x + np.sin(az) * y) + np.sin(el) * z
    # The distal landmarks are noisy when the thumb is hidden by the object.
    # Bound the extended length instead of extrapolating a spurious depth.
    length = np.clip(np.linalg.norm(kp[4] - kp[1]), 0.100, 0.115)
    tips = np.linspace(kp[4], kp[1] + length * direction, 7)
    thumb = np.linspace(kp[1], tips, 12).reshape(-1, 3)
    # The other fingers extend towards the knuckles' forward direction.
    # Integrate the open pose's three joint angles from the measured MCPs.
    joints = kp[5:].reshape(4, 4, 3)
    lengths = np.array([[.245, .143, .097], [.266, .170, .108],
                        [.244, .165, .107], [.204, .117, .093]]) * .19
    angles = np.cumsum([.10, .12, .08])[:, None]
    directions = np.cos(angles) * x + np.sin(angles) * z
    extended = joints[:, :1] + np.cumsum(lengths[:, :, None] * directions, axis=1)
    opened = np.concatenate((joints[:, :1], extended), axis=1)
    fingers = np.linspace(joints, opened, 7)
    segments = np.linspace(fingers[:, :, :-1], fingers[:, :, 1:], 4)
    return np.vstack((thumb, segments.reshape(-1, 3)))


def release_clear(p, R, sweep, radius):
    """Clear the closing fingers, hand body, camera and the wrist during release."""
    q = (sweep - p) @ R
    # Link 7 as in grasp_pose_base's thumb check.
    if np.any((q[:, 2] < -0.12 + radius) & (q[:, 2] > -0.26 - radius)
              & (np.hypot(q[:, 0], q[:, 1]) < 0.05 + radius)):
        return False
    body, finger, _, camera = boxes(0.08)
    center, half = finger
    closed_to_open = ((0., 0., center[2]), (half[0], center[1] + half[1], half[2]))
    for c, h in (body, closed_to_open, camera):
        # Most release samples are well outside the box. Evaluate distances
        # componentwise instead of materialising three (n, 3) arrays per box.
        dx = np.maximum(np.abs(q[:, 0] - c[0]) - h[0], 0.)
        dy = np.maximum(np.abs(q[:, 1] - c[1]) - h[1], 0.)
        dz = np.maximum(np.abs(q[:, 2] - c[2]) - h[2], 0.)
        if np.any(dx * dx + dy * dy + dz * dz <= radius ** 2):
            return False
    return True


def lift_clear(p, R, hand, radii, margin, rise=0.12):
    """Check the finger sweep and vertical return against a static hand cloud.

    In tool coordinates each hand point travels a segment opposite the lift.
    Intersect its time interval in all three box slabs. Expanding each face by
    the point radius is conservative near edges and corners.
    """
    if not len(hand) or not np.isfinite(hand).all() or not np.isfinite(radii).all():
        return False
    local = (hand - p) @ R
    delta = rise * R[2]
    body, finger, _, camera = boxes(.08)
    center, half = finger
    jaws = ((0., 0., center[2]), (half[0], center[1] + half[1], half[2]))
    return _sweep_clear(local, (body, jaws, camera), delta, radii, margin)


def _sweep_clear(local, geometry, delta, radii, margin):
    """Sweep each box by delta in the TCP frame, including both endpoints."""
    for c, h in geometry:
        first, last = 0., 1.
        for axis, step in enumerate(delta):
            gap = local[:, axis] - c[axis]
            extent = h[axis] + radii + margin
            if abs(step) < 1e-12:
                last = np.where(np.abs(gap) <= extent, last, -1.)
            else:
                mid, span = gap / step, extent / abs(step)
                first = np.maximum(first, mid - span)
                last = np.minimum(last, mid + span)
        if np.any(first <= last):
            return False
    return True


def path_clear(p, R, hand, radii, obj, margin):
    """Straight final approach and vertical exits, at a fixed wrist heading.

    The hand must clear every aperture on closure, reopening and lift.
    The object may contact the pads during closure. If the grasp fails it
    stays in place while the open gripper retreats. A held object moves
    with the gripper, keeping its clearance from the camera and housing.
    """
    if (hand is None or obj is None or not len(obj) or not np.isfinite(obj).all()
            or not np.isfinite(R).all() or not np.isfinite(p).all()
            or not np.isfinite(margin) or margin < 0. or np.any(np.asarray(radii) < 0.)):
        return False
    if not lift_clear(p, R, hand, radii, margin):
        return False
    # Sweep backwards from the grasp to the standoff. This covers the
    # entire descent, including gaps between the old sampled offsets.
    approach = (0., 0., -max(BACK))
    opened = boxes(.08)
    if not _sweep_clear((hand - p) @ R, opened, approach, radii, margin):
        return False
    # Retain object_free's 8 mm around the D405 and housing in addition
    # to the path margin. The failed-close retreat starts after reopening.
    guarded = [(c, np.asarray(h) + (.008 if i in (0, 3) else 0.)) for i, (c, h) in enumerate(opened)]
    local = (obj - p) @ R
    return (_sweep_clear(local, guarded, approach, 0., margin)
            and _sweep_clear(local, guarded, .075 * R[2], 0., margin))


def closing_clearance(p, R, H, radii):
    """Gap to the observed hand as both fingers sweep from fully open to closed."""
    center, half = boxes(.08)[1]
    local = (H - p) @ R
    local[:, 2] -= center[2]
    outside = np.maximum(np.abs(local) - [half[0], center[1] + half[1], half[2]], 0.)
    return float((np.linalg.norm(outside, axis=1) - radii).min(initial=np.inf))


def hand_clearance(p, R, H, r, opening=0.08):
    """Smallest signed distance to the hand at the sampled approach poses."""
    local = ((H - p) @ R).T
    d = np.inf
    for c, h in boxes(opening):
        x, y, z = _box_gaps(local, c, h, BACK)
        inside = np.minimum(np.maximum(np.maximum(x, y), z), 0.0)
        outside = np.sqrt(np.maximum(x, 0.)**2 + np.maximum(y, 0.)**2 + np.maximum(z, 0.)**2)
        d = min(d, float((inside + outside - r).min()))
    return d


OBJECT_BACK = (0.0, 0.03, 0.06, 0.09)


def _object_gap(local, c, h):
    x, y, z = _box_gaps(local, c, h, OBJECT_BACK)
    return float(np.maximum(np.maximum(x, y), z).min())


def object_free(p, R, P, opening=0.08):
    """Keep 8 mm around the hand body and D405 and check the open fingers."""
    local = ((P - p) @ R).T
    for i, (c, h) in enumerate(boxes(opening)):
        if _object_gap(local, c, h) < (0.008 if i in (0, 3) else -0.001):
            return False
    return True


def finger_margin(p, R, P, opening=0.08):
    """Minimum gap in metres from the two open fingers over the last 9 cm."""
    local = ((P - p) @ R).T
    return min(_object_gap(local, c, h) for c, h in boxes(opening)[1:3])


# 14/12/2026 (twin, 32 side grasps of the can: the TCP >= 2 cm in front of its axis held 9/16, within 2 cm 15/16; a round object
# seen from the side shows only its front half, so 0.5 x the depth seen put the fingers ~1.8 cm in, closing in front of the axis: the
# can squeezed out of the fingers): SIDE_DEEP = for an approach nearly horizontal the deepest close reaches half the slice's width
# (the middle of a round or square object) instead of half the depth seen; the hand-clearance check still drops what touches the hand
SIDE_DEEP = False
# 14/12 (twin, all variants: the mouse closed along its 11 cm length 0/9, the box along its 11 cm 0/5: the top slice of a dome or of
# a lying box looked narrow, the fingers pinched only its top): FULL_SLICE = a closing whose slice is wider than the opening at ANY
# depth is not taken (the fingers cannot go down past it)
FULL_SLICE = False
# 14/12 (twin: the can taken from above 39/65, from the side 20/23; standing() wants 8 cm of height in the D405's points, the can's
# lower part hidden by the hand / out of view): STAND_FROM_PALM = the height is also measured from the giver's palm under the object
STAND_FROM_PALM = False
MARGIN_ON = False                      # 13/12: the grasp node sets it with rules_margin_w > 0 (the margin costs time)
MARGIN_FAR = 0.015                     # 13/12: the fingers this far from the object on the way in: no cost (rules_margin_w)


def standing(P, H=None):
    """An object standing up (the user: "the can standing on the palm: from the side; lying: from above"): taller than 8 cm and than
    1.2 times its horizontal long side."""
    h = float(np.ptp(P[:, 2]))
    if STAND_FROM_PALM and H is not None and len(H):
        Hn = H[np.linalg.norm(H[:, :2] - P[:, :2].mean(0), axis=1) < 0.06]       # the hand under the object
        if len(Hn):
            h = max(h, float(P[:, 2].max() - np.percentile(Hn[:, 2], 90)))
    A = P[:, :2] - P[:, :2].mean(0)
    long_ = max(float(np.ptp(A @ np.array([np.cos(t), np.sin(t)]))) for t in np.radians(np.arange(0.0, 180.0, 15.0)))
    return h >= 0.08 and h >= 1.2 * long_


def reachable(p, a):
    return float(np.linalg.norm(p - REACH_BACK * a - SHOULDER)) <= REACH


def across(P, ctr, a, y, H, r, reach, preopen, side, kind, out):
    """The grasps that come along a and close along y, at every place along the object: appended to out."""
    x = np.cross(y, a)
    L = (P - ctr) @ x
    places = np.arange(np.ceil(L.min() * 100) + 1, np.floor(L.max() * 100), 1.5) / 100.0 if np.ptp(L) > 0.03 else (0.0,)
    for s in places:
        S = P[np.abs(L - s) < 0.0105]
        if len(S) < 8:
            continue
        yy, zz, xs0 = (S - ctr) @ y, (S - ctr) @ a, (S - ctr) @ x - s
        if FULL_SLICE and float(np.ptp(yy)) > MAX_OPEN:
            continue
        cap = 0.5 * np.ptp(zz) + 0.002
        if SIDE_DEEP and abs(a[2]) < 0.7:
            cap = max(cap, 0.5 * float(np.ptp(yy)))
        for d_ in sorted({min(m, cap) for m in (0.014, 0.022, 0.032)}):
            z0 = zz.min() + d_
            n = zz <= z0 + 0.012                     # what is between the fingers: down to their tips
            if n.sum() < 6:
                continue
            w = float(np.ptp(yy[n]))
            if w > MAX_OPEN:
                continue
            lo, hi = yy[n][xs0[n] < -0.003], yy[n][xs0[n] > 0.003]
            # a corner or the very end (the pads meet slanted faces): the last resort, but better than asking for another
            # offer (the user, 11/12: "where I labelled a corner it was the only way to take it as it was offered")
            corner = min(len(lo), len(hi)) < 3 or abs(np.ptp(lo) - np.ptp(hi)) > 0.010
            p = ctr + s * x + 0.5 * (yy[n].max() + yy[n].min()) * y + z0 * a
            add(P, ctr, p, a, x, y, w, d_, H, r, reach, preopen, side, kind, corner, out)


def add(P, ctr, p, a, x, y, w, depth, H, r, reach, preopen, side, kind, corner, out):
    if reach and not reachable(p, a):
        return
    off = float(np.linalg.norm((ctr - p) - ((ctr - p) @ a) * a))      # the middle of the object from the grasp's axis
    for sg in (1.0, -1.0):
        R = np.column_stack([sg * x, sg * y, a])
        for op in sorted({0.08, min(0.08, w + PREOPEN)} if preopen else {0.08}):
            c = hand_clearance(p, R, H, r, op)
            if c >= HAND_MIN and object_free(p, R, P, op):
                out.append(dict(p=p, R=R, tilt=float(np.degrees(np.arccos(np.clip(-a[2], -1.0, 1.0)))), width=w, off=off, clear=c, opening=op,
                                depth=depth, corner=bool(corner), side=side, kind=kind,
                                fmargin=finger_margin(p, R, P, op) if MARGIN_ON else None))


def opening_of(P, A, ctr):
    """(axis out of the opening, radius) of a container (cup, glass, bowl), or None: one end of the object is a ring with nothing
    in the middle, looking up (within 50 deg)."""
    for k in range(3):
        for sg in (1.0, -1.0):
            u = sg * A[k]
            if u[2] < np.cos(np.radians(50.0)):
                continue
            h = (P - ctr) @ u
            top = P[h > h.max() - 0.015]
            q = (top - ctr) - ((top - ctr) @ u)[:, None] * u
            c = 0.5 * (q.max(0) + q.min(0))
            rad = np.linalg.norm(q - c, axis=1)
            R = float(np.median(rad))
            deep = P[(h < h.max() - 0.02)]
            if len(top) > 40 and 0.02 < R < 0.07 and float(np.mean(rad < 0.55 * R)) < 0.02 and len(deep) > 40:
                a1 = np.arctan2(q @ np.cross(u, A[(k + 1) % 3]), q @ A[(k + 1) % 3])
                if len(np.unique((a1 // (np.pi / 6)).astype(int))) >= 10:      # all round
                    return u, R, ctr + c + float(h.max()) * u
    return None


def find_opening(P):
    """opening_of on the object's own axes: (axis out, radius, middle of the rim) or None."""
    P = np.asarray(P, float)
    if len(P) < 80:
        return None
    A, m = box_axes(P), P.mean(0)
    q = (P - m) @ A.T
    return opening_of(P, A, m + 0.5 * (q.max(0) + q.min(0)) @ A)


def follow_opening(P, opening, tol=0.005, most=0.03):
    """23/12/2026 (the cup: seen hollow in 75 decisions of 125, the others took it as a full box): a rim seen before, put on the points
    of now, of which only a part may be there: its radius and axis kept, its height and middle fitted. None if they do not lie on it."""
    u, R, c0 = opening
    P = np.asarray(P, float)
    if len(P) < 40:
        return None
    h = P @ u
    top = float(np.percentile(h, 99.5))
    c, q = c0 + (top - c0 @ u) * u, P[h > top - 0.012]
    if len(q) < 25:
        return None
    for _ in range(40):
        v = q - c
        v -= (v @ u)[:, None] * u
        d = np.maximum(np.linalg.norm(v, axis=1), 1e-6)
        c = c + np.mean(((d - R) / d)[:, None] * v, axis=0)
    v = q - c
    d = np.linalg.norm(v - (v @ u)[:, None] * u, axis=1)
    if float(np.median(np.abs(d - R))) > tol or float(np.linalg.norm(c - c0)) > most:
        return None
    return u, R, c


def same_place(now, ref, tol):
    """True when the points of now lie on the cloud ref where it is: the object has not moved, whatever the tracked palm says."""
    if now is None or ref is None or len(now) < 60 or len(ref) < 60:
        return False
    from scipy.spatial import cKDTree
    return float(np.median(cKDTree(ref).query(now[::max(1, len(now) // 400)])[0])) <= tol


def sphere_fit(P):
    """Fit a partially visible sphere. Reject flat patches, long objects and poorly supported fits."""
    if len(P) < 80 or not np.isfinite(P).all():
        return None
    mid = P.mean(0)
    q = P - mid
    A = np.column_stack((2. * q, np.ones(len(q))))
    d2 = (q * q).sum(1)
    keep = np.ones(len(P), dtype=bool)
    for _ in range(4):
        b, _, rank, _ = np.linalg.lstsq(A[keep], d2[keep], rcond=None)
        if rank < 4:
            return None
        radius = np.sqrt(max(0., b[3] + b[:3] @ b[:3]))
        error = np.abs(np.linalg.norm(q - b[:3], axis=1) - radius)
        threshold = np.percentile(error, 85)
        keep = error <= threshold
    if not 0.015 <= radius <= MAX_OPEN / 2 or threshold > 0.0015:
        return None
    # The visible cap must cover enough of the curvature in all directions.
    if np.linalg.eigvalsh(np.cov(q[keep].T))[0] < (0.1 * radius) ** 2:
        return None
    return mid + b[:3], radius


def sphere_grasps(P, H, r, reach, preopen):
    """Aim the pads at the equator, without relying on the visible centroid."""
    fit = sphere_fit(P)
    if fit is None:
        return []
    center, radius = fit
    out = []
    radial = np.arctan2(center[1], center[0])
    for tilt in (0., 15., 30., 45.):
        for az in radial + np.radians(np.arange(-90., 91., 15.)):
            u = np.array([np.cos(az), np.sin(az), 0.])
            y = np.cross(Z, u)
            a = u * np.sin(np.radians(tilt)) - Z * np.cos(np.radians(tilt))
            for roll in ((0.,) if tilt == 0. else (-45., -22.5, 0., 22.5, 45.)):
                phi = np.radians(roll)
                closing = y * np.cos(phi) + np.cross(a, y) * np.sin(phi)
                for back in (0., 0.006, 0.012):
                    add(P, center, center - back * a, a, np.cross(closing, a), closing, 2. * radius, radius - back,
                        H, r, reach, preopen, tilt, 'sphere', False, out)
    return out


def upright_grasps(P, mid, H, r, reach, preopen, out):
    """Use the full visible span for tall solids. A short slice can be just the near wall."""
    top = float(np.percentile(P[:, 2], 98))
    radial = np.arctan2(mid[1], mid[0])
    for az in radial + np.radians([0., -15., 15., -30., 30.]):
        horizontal = np.array([np.cos(az), np.sin(az), 0.])
        y = np.cross(Z, horizontal)
        span = P @ y
        width = float(np.ptp(span))
        if width > MAX_OPEN:
            continue
        center = mid + (0.5 * (span.min() + span.max()) - mid @ y) * y
        for tilt in (60., 55.):
            a = horizontal * np.sin(np.radians(tilt)) - Z * np.cos(np.radians(tilt))
            for dz in (0.023, 0.033):
                p = center.copy()
                p[2] = top - dz
                if np.count_nonzero(np.abs(P[:, 2] - p[2]) < FINGER[0]) < 8:
                    continue
                for back in (0., 0.007):
                    pad = p - back * horizontal
                    depth = float(((pad - P) @ a).max())
                    add(P, mid, pad, a, np.cross(y, a), y, width, min(depth, 0.032),
                        H, r, reach, preopen, 90. - tilt, 'upright', False, out)


def round_body(P, most=40.):
    """A standing round solid (can, bottle, spray) from the part of it that the cameras see: (axis up, a point of the axis, radius), or None.
    The axis is the direction within `most` deg of the vertical to which the surface is parallel (the side) or square (the lid): from the
    normals, right within 3 deg on 30 decisions of the twin, where the smallest footprint of the visible half was 17 off. Then the circle."""
    from scipy.spatial import cKDTree
    P = np.asarray(P, float)
    if len(P) < 120:
        return None
    Q = P[::max(1, len(P) // 1500)]            # the lid is seen best: enough of them on the side too
    dist, idx = cKDTree(P).query(Q, k=24, distance_upper_bound=0.012)
    seen = np.isfinite(dist)
    X = np.where(seen[..., None], P[np.minimum(idx, len(P) - 1)], 0.)
    m = np.maximum(seen.sum(1), 1)
    X = (X - (X.sum(1) / m[:, None])[:, None]) * seen[..., None]
    val, vec = np.linalg.eigh(np.einsum('nki,nkj->nij', X, X) / m[:, None, None])
    flat = (m >= 8) & (val[:, 0] < 0.15 * val[:, 1])
    N, Q = vec[flat, :, 0], Q[flat]
    if len(N) < 60:
        return None
    u, about, step = Z, np.array([Z, [1., 0., 0.], [0., 1., 0.]]), 4.
    for wide in (most, 3.):                       # the whole cone, then round the best one
        t, f = np.meshgrid(np.radians(np.arange(0., wide + 0.1, step)), np.radians(np.arange(0., 360., 20.)))
        U = np.column_stack([np.cos(t.ravel()), np.sin(t.ravel()) * np.cos(f.ravel()), np.sin(t.ravel()) * np.sin(f.ravel())]) @ about
        c = np.abs(N @ U.T)
        off = np.minimum(np.minimum(c, np.sqrt(np.maximum(1. - c * c, 0.))), 0.35).mean(0)
        u = U[int(off.argmin())]
        x = np.cross(np.array([0., 1., 0.]), u)
        x /= np.linalg.norm(x)
        about, step = np.array([u, x, np.cross(u, x)]), 1.
    E = about[1:].T
    side = np.abs(N @ u) < 0.35
    q = Q[side] @ E
    ok = np.ones(len(q), bool)
    for _ in range(4):                            # the circle through the side, the stray points left out
        if ok.sum() < 30:
            return None
        b = np.linalg.lstsq(np.column_stack([2. * q[ok], np.ones(ok.sum())]), (q[ok] ** 2).sum(1), rcond=None)[0]
        R = float(np.sqrt(max(b[2] + b[:2] @ b[:2], 0.)))
        miss = np.abs(np.linalg.norm(q - b[:2], axis=1) - R)
        ok = miss < max(0.003, 1.5 * float(np.median(miss)))
    a = np.degrees(np.arctan2(*(q[ok] - b[:2]).T))
    out = (q[ok] - b[:2]) / np.maximum(np.linalg.norm(q[ok] - b[:2], axis=1), 1e-9)[:, None]
    n = N[side][ok] @ E
    skew = np.median(np.abs(n[:, 0] * out[:, 1] - n[:, 1] * out[:, 0]))      # a flat side does not face away from the middle
    if not (0.015 < R <= 0.5 * MAX_OPEN and np.median(miss) < 0.003 and ok.mean() > 0.7 and off.min() < 0.15 and skew < 0.2
            and len(np.unique((a // 15.).astype(int))) >= 6):      # a round side, seen over at least a quarter of a turn; not a ball
        return None
    if np.mean(np.linalg.norm(P @ E - b[:2], axis=1) < R + 0.005) < 0.85:      # the circle holds the whole of it, not a part (a can read 4.1 cm wide)
        return None
    return u, E @ b[:2] + np.mean(P @ u) * u, R


def body_grasps(P, H, r, base=None, reach=True):
    """23/12/2026 (the user: "try the can from the side too, on its body"; twin, 43 side grasps of a can standing on the palm: within 8 mm of
    its axis across held 20/20, farther 14/23; up to 3 cm over its middle 26/26, higher, near the lid, 8/17; from above 45-55 % complete): a
    standing round solid (round_body, it may lean) taken across its body: coming level or up to 45 deg over, at the middle of its height or
    up to 2 cm over it where the hand below asks for it, the pads 0.9 or 1.4 cm before its axis (R 3.3 cm). base = a point of the palm under it (its
    lower part is hidden). [] when it is not round, not standing or too wide. Then the grasps from above through its axis ('lid')."""
    P, out, body = np.asarray(P, float), [], round_body(P)
    if body is None:
        return out
    u, c, R = body
    k = P @ u
    top, low = np.percentile(k, 98), np.percentile(k, 2)
    if base is not None:
        low = min(low, float(base @ u))
    if top - low < max(0.08, 2.4 * R):
        return out
    mid = c + (0.5 * (top + low) - c @ u) * u
    q = P - c
    solid = P[np.linalg.norm(q - (q @ u)[:, None] * u, axis=1) < R + 0.004]      # without the few stray points round it
    f0, near = np.arctan2(mid[1], mid[0]), max(0.005, R - 0.024)      # the Franka Hand's body starts 3.7 cm behind the pads: 1.3 cm off the front of the can (the live check wants 0.8, on 1 cm voxels)
    for az in np.radians([0., -15., 15., -30., 30., -45., 45., -60., 60.]):
        h = np.array([np.cos(f0 + az), np.sin(f0 + az), 0.])                     # coming from the robot's side
        h -= (h @ u) * u
        h /= np.linalg.norm(h)
        y = np.cross(u, h)
        for el in np.radians([15., 0., 30., 45.]):
            a = np.cos(el) * h - np.sin(el) * u
            for up in (0., 0.01, 0.02):
                for back in (near, near + 0.005):
                    add(solid, mid, mid + up * u - back * h, a, np.cross(y, a), y, 2. * R, R - back, H, r, reach, False,
                        abs(np.degrees(el) - 15.) + 0.3 * abs(np.degrees(az)), 'body', False, out)
        # where the hand is in the way: from above, the closing through the axis too (28 cans: from above 7 mm off it, 7 mm of room a side)
        for el in np.radians([90., 75., 60.]):
            a = np.cos(el) * h - np.sin(el) * u
            for deep in (0.024, 0.018):
                p = c + (top - deep - c @ u) * u
                add(solid, p, p, a, np.cross(y, a), y, 2. * R, deep, H, r, reach, False, np.degrees(np.pi / 2 - el) + 0.3 * abs(np.degrees(az)), 'lid', False, out)
    return out


def body_first(ordered, clear=HAND_PREFER):
    """The grasps through the axis of a standing round body before the others, across it first, then from above; the order kept; not those
    nearer to the hand than `clear` or that the arm does not reach (its local IK failed: factor 0.2)."""
    place = {'body': 0, 'lid': 1}
    return sorted(ordered, key=lambda c: place.get(c['kind'], 2) if c['clear'] >= clear and c.get('reach', 1.) > 0.2 else 2)


def varied(ordered, limit, apart_deg=25., apart_m=0.015):
    """The first `limit` of the ordered grasps that come from another side (apart_deg) or are at another place (apart_m) than those taken before:
    a list of near copies is refused all together by the live checks (23/12: the first two across a can were the same one with the fingers
    swapped in 7 decisions of 7)."""
    pick, c_ = [], np.cos(np.radians(apart_deg))
    for c in ordered:
        if len(pick) == limit:
            break
        if all(c['R'][:, 2] @ q['R'][:, 2] < c_ or np.linalg.norm(c['p'] - q['p']) > apart_m for q in pick):
            pick.append(c)
    return pick


def face_approaches(y):
    """Approaches perpendicular to the closing axis, starting closest to vertical."""
    down = -Z + y[2] * y
    if np.linalg.norm(down) < 1e-6:
        down = np.array([1., 0., 0.]) - y[0] * y
    down /= np.linalg.norm(down)
    side = np.cross(y, down)
    for angle in np.radians(np.arange(-90., 91., 15.)):
        yield np.cos(angle) * down + np.sin(angle) * side


def candidates(P, H, r, reach=False, preopen=True, upright=False, aligned=False, rim_reserve=0., rim_lean_deg=0., mid_tilt=False, opening=None):
    """All the grasps that fit: list of dict(p, R, tilt, width, off, clear, ...). side = how far (deg) the approach is from the best
    one for this object: the cost's main term."""
    P = np.asarray(P, float)
    A, mid, out = box_axes(P), 0.5 * (P.max(0) + P.min(0)), []
    ctr = P.mean(0) + sum(a * 0.5 * (((P - P.mean(0)) @ a).max() + ((P - P.mean(0)) @ a).min()) for a in A)
    ext = [float(np.ptp((P - ctr) @ a)) for a in A]
    to_obj = np.arctan2(mid[1], mid[0])
    behind = lambda a: a[:2] @ mid[:2] < -0.5 * np.linalg.norm(mid[:2]) * np.hypot(a[0], a[1]) - 1e-9     # from behind the hand
    # a container: on its rim, straight down its opening, one finger in and one out (the user: "perfect for the cup")
    o = opening_of(P, A, ctr)
    if o is None:
        o = opening   # seen before in this offer (follow_opening)
    if o is not None:
        u, R, rim = o
        # A fixed 22 mm insertion can put the fingertips through a low ring
        # into the palm. Reserve space below the pad, using the observed wall.
        insertion = .022
        if rim_reserve > 0.:
            height = float(np.percentile((rim - P) @ u, 98))
            insertion = max(.007, min(insertion, height - rim_reserve))
        e = np.cross(u, A[0] if abs(u @ A[0]) < 0.9 else A[1])
        e /= np.linalg.norm(e)
        f = np.cross(u, e)
        for lean in (0.0, 10.0, 20.0):
            for t in np.radians(np.arange(0.0, 360.0, 15.0)):
                rad = np.cos(t) * e + np.sin(t) * f
                tan = np.cross(u, rad)
                for s_ in ((1.0,) if lean == 0.0 else (1.0, -1.0)):
                    a = -np.cos(np.radians(lean)) * u + s_ * np.sin(np.radians(lean)) * tan      # leaning along the rim only
                    q = P - rim
                    n = (np.abs(q @ tan) < 0.0105) & (np.abs(q @ rad - R) < 0.025) & (q @ u > -(insertion + .012))
                    if n.sum() < 6:
                        continue
                    w = float(np.ptp(q[n] @ rad))
                    p = rim + 0.5 * ((q[n] @ rad).max() + (q[n] @ rad).min()) * rad - insertion * u
                    add(P, ctr, p, a, np.cross(rad, a), rad, w, insertion, H, r, reach, preopen, lean - 25.0, 'rim', w > 0.03, out)
                    # A far rim can be unreachable vertically. Bring the wrist
                    # towards the shoulder, keeping the jaw axis radial in
                    # the plane perpendicular to the new approach.
                    if lean == 0. and rim_lean_deg > 0. and not reachable(p, a):
                        direction = p - SHOULDER
                        direction -= (direction @ u) * u
                        length = np.linalg.norm(direction)
                        if length < 1e-6:
                            continue
                        angle = np.radians(min(rim_lean_deg, 20.))
                        approach = -np.cos(angle) * u + np.sin(angle) * direction / length
                        jaw = rad - (rad @ approach) * approach
                        jaw /= np.linalg.norm(jaw)
                        width = float(np.ptp(q[n] @ jaw))
                        if width <= MAX_OPEN:
                            # The gripper housing leans over the opposite wall.
                            # Keep room for it by limiting the insertion.
                            depth = min(insertion, .012)
                            pad = p + (insertion - depth) * u
                            add(P, ctr, pad, approach, np.cross(jaw, approach), jaw, width, depth,
                                H, r, reach, preopen, np.degrees(angle) - 25., 'rim', width > .03, out)
    # a long object: square to its own axis, whatever its slope (the user: "perpendicular to the screwdriver itself, not to the table")
    if ext[0] >= 2.0 * ext[1]:
        l = A[0]
        a0 = -Z + (Z @ l) * l
        if np.linalg.norm(a0) < 0.35:                # nearly upright: from the robot's side
            a0 = np.r_[mid[:2], 0.0] - (np.r_[mid[:2], 0.0] @ l) * l
        a0 /= np.linalg.norm(a0)
        for phi in (0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0, 60.0, -60.0, 75.0, -75.0, 90.0, -90.0):
            a = np.cos(np.radians(phi)) * a0 + np.sin(np.radians(phi)) * np.cross(l, a0)
            if phi and behind(a):
                continue
            across(P, ctr, a, np.cross(a, l), H, r, reach, preopen, abs(phi), 'across', out)
    seen, up = [], standing(P, np.asarray(H, float) if H is not None else None)
    if upright and up and o is None:
        upright_grasps(P, mid, H, r, reach, preopen, out)
    # A low object near the reach limit can be unreachable at 15 degrees,
    # while the 30 degree approach puts an open finger on the palm.
    for tilt in (sorted((*TILTS, 22.5)) if mid_tilt else TILTS):
        for az in (AZIMUTHS if tilt > 0 else (0.0,)):
            t, f = np.radians(tilt), to_obj + np.radians(az)          # az 0: coming from the robot's side
            a = np.array([np.sin(t) * np.cos(f), np.sin(t) * np.sin(f), -np.cos(t)])
            if tilt > 0 and behind(a):
                continue
            skew = float(np.degrees(np.arcsin(min(1.0, abs(a @ A[0]))))) if ext[0] >= 2.0 * ext[1] else 0.0      # off square to a long object
            for k in range(3):
                y = A[k] - (A[k] @ a) * a
                if np.linalg.norm(y) < 0.9:      # not across a diagonal (the USB stick: 4.4 cm instead of its 2.2)
                    continue
                y /= np.linalg.norm(y)
                if any(a @ s[0] > 0.999 and abs(y @ s[1]) > 0.995 for s in seen):
                    continue
                seen.append((a, y))
                across(P, ctr, a, y, H, r, reach, preopen, (abs(90.0 - tilt) if up else tilt) + 2.0 * skew, 'box', out)
    # Projecting a face normal onto a fixed approach can skew the jaws by
    # up to 26 degrees. Also try preserving the normal and moving the wrist.
    # Retain oblique alternatives if the square approach is obstructed.
    if aligned and o is None:
        for y, width in zip(A, ext):
            if width > MAX_OPEN:
                continue
            for a in face_approaches(y):
                if behind(a) or any(a @ v > 0.999 and abs(y @ u) > 0.9999 for v, u in seen):
                    continue
                tilt = np.degrees(np.arccos(np.clip(-a[2], -1., 1.)))
                skew = np.degrees(np.arcsin(min(1., abs(a @ A[0])))) if ext[0] >= 2. * ext[1] else 0.
                across(P, ctr, a, y, H, r, reach, preopen,
                       (abs(90. - tilt) if up else tilt) + 2. * skew, 'box', out)
        for c in out:
            if c['kind'] == 'box':
                c['face_angle'] = np.degrees(np.arccos(np.clip(np.max(np.abs(A @ c['R'][:, 1])), 0., 1.)))
    for c in out:
        c['min_ext'] = min(ext)
    return out


def pad_offset(points, p, R):
    """Distance in the pad plane between the two predicted contact patches."""
    q = (points - p) @ R
    q = q[(np.abs(q[:, 0]) <= FINGER[0]) & (q[:, 2] <= 0.012)]
    if len(q) < 8:
        return None
    y = q[:, 1]
    left = q[y <= y.min() + .004]
    right = q[y >= y.max() - .004]
    delta = right.mean(0) - left.mean(0)
    return float(np.hypot(delta[0], delta[2]))


def cost(c, w=W):
    return (w['tilt'] * c['side'] / 90.0 + w['hand'] * max(0.0, 1.0 - c['clear'] / HAND_FAR) + w['middle'] * c['off'] / 0.08
            + w['width'] * c['width'] / MAX_OPEN + w.get('shallow', 0.0) * (1.0 - c['depth'] / 0.034)
            + w.get('face', 0.) * min(1., c.get('face_angle', 0.) / 25.)
            + w.get('pad_offset', 0.0) * min(1., c.get('pad_offset', 0.) / .025)
            + w.get('reach', 0.0) * (1.0 - c.get('reach', 1.0))
            + w.get('turn', 0.0) * c.get('turn', 0.0) / 180.0                     # the tool's turn from where it is now (fewer motions)
            + (w.get('wide', 0.0) if c.get('min_ext', 0.0) < WIDE_NEEDS_THIN or WIDE_NEEDS_THIN <= 0.0 else 0.0) * max(0.0, (c['width'] - 0.055) / 0.020)      # nearly the whole opening: the thickness instead
            # 12/12 (twin RI: the ball (7 cm) taken 1.9-4 cm wide and the can (6.6) 1.4-3.3: 'wide' sent round objects with no thinner
            # side to a slice of their cap, where they slip): WIDE_NEEDS_THIN > 0 keeps 'wide' for objects that have a side under it
            + w.get('corner', 1.0) * c['corner'] + w.get('thin', 0.0) * max(0.0, 1.0 - c['width'] / 0.012)      # a thin edge or a small part sticking out
            # 12/12 night (twin RU + RY, 176 hand-overs: the right hand held 79 %, the left 94 %; the failed closes ran 12 deg from the giver's
            # fingers, the held ones 30-57 deg): closing within 60 deg of the giver's finger axis ('along', set by the grasp node from the
            # D405 skeleton) costs this much more; 0 (default) = off
            + w.get('along', 0.0) * max(0.0, (c.get('along', 0.0) - 0.5) / 0.5)
            # 13/12: the fingers' gap to the object on the way in under MARGIN_FAR costs this much (0 = off)
            + w.get('margin', 0.0) * max(0.0, 1.0 - (c.get('fmargin') if c.get('fmargin') is not None else MARGIN_FAR) / MARGIN_FAR))


def grasp(P, H, r, w=W, R_now=None, **kw):
    """The grasp of the rules, or None (nothing fits: ask for another offer). R_now: the tool's rotation now -> 'turn' (deg) in the cost."""
    C = candidates(P, H, r, **kw)
    if C and min(c['width'] for c in C) > 0.045:
        # 11/12 (the box taken 2.4 cm off its middle and dropped): 'wide' pushes to the thickness only where there is one to take
        w = dict(w, wide=0.0)
    return ranked(C, w, R_now)[0] if C else None


def ranked(C, w=W, R_now=None):
    """The candidates best first: those at least HAND_PREFER from the hand before the others (12/12, bench of the 6 sets, rules +
    evaluator: grasps chosen < 5 mm from the hand touched it in 60 % of the scenes, 5-10 mm in 14 %, over 1 cm 2.5 %; at 8 mm none
    of the 44 twin choices the user approved changes), then by cost."""
    if C and R_now is not None:
        # Score only feasible headings. A symmetric flip may put the camera
        # against the hand and is then absent from the candidates.
        traces = np.einsum('ij,nij->n', R_now, [c['R'] for c in C])
        turns = np.degrees(np.arccos(np.clip((traces - 1.) / 2., -1., 1.)))
        C = [dict(c, turn=float(turn)) for c, turn in zip(C, turns)]
    return sorted(C, key=lambda c: (c['clear'] < HAND_PREFER, cost(c, w)))


def shortlist(ordered, limit, unique=False):
    """Select ranked poses for GQ5. Its roll encoding is periodic over 180 degrees."""
    pick = []
    for c in ordered:
        for q in pick:
            if np.linalg.norm(c['p'] - q['p']) > 0.01:
                continue
            relative = c['R'].T @ q['R']
            trace = np.trace(relative)
            # trace(relative @ diag(-1, -1, 1)) without a second matrix product.
            if trace >= 2.8 or (unique and 2.0 * relative[2, 2] - trace >= 2.8):
                break
        else:
            pick.append(c)
            if len(pick) == limit:
                break
    return pick


def ad_weights(weights):
    """AD's face and contact preferences with exactly the same safety constraints as CE."""
    return dict(weights, face=.25, pad_offset=.25)


def pad_support(candidate, clouds):
    """Count distinct registered views supporting the two expected jaw contacts."""
    width = candidate['width']
    if width <= 0. or width > MAX_OPEN:
        return 0
    votes = 0
    for cloud in clouds:
        x, y, z = ((cloud - candidate['p']) @ candidate['R']).T
        near_pad = (np.abs(x) <= FINGER[0]) & (z >= -.015) & (z <= .010)
        # Disjoint contact bands, also for thin objects. Missing support
        # only affects ordering, since a surface may be hidden.
        tolerance = min(.008, .35 * width)
        if all(np.count_nonzero(near_pad & (np.abs(y - sign * width / 2) <= tolerance)) >= 3 for sign in (-1, 1)):
            votes += 1
    return votes


def adaptive_order(pool, weights, clouds, limit):
    """Compare the best remaining CE and AD grasps once per geometric decision."""
    ce = ranked(pool, weights)
    ad = ranked(pool, ad_weights(weights))
    support = {id(c): pad_support(c, clouds) for c in pool}
    selected = []
    while ce and len(selected) < limit:
        a, b = ce[0], ad[0]
        # Never exchange a grasp for one in a worse clearance tier. A
        # factor of 0.2 is the local IK failure sentinel, not a hard veto.
        choice = a
        if a is not b and (a['clear'] < HAND_PREFER) == (b['clear'] < HAND_PREFER):
            sa, sb = support[id(a)], support[id(b)]
            if ((b['reach'] > .2 >= a['reach'] and sb >= sa)
                    or (b['reach'] >= a['reach'] - .05 and b['reach'] > .2 and sb >= 2 and sb > sa)):
                choice = b
        selected.append(choice)
        ce = [c for c in ce if c is not choice]
        ad = [c for c in ad if c is not choice]
    return selected


def pad_edge(points, p, R):
    """Object on the shorter side of the pads' middle, across the fingers, and half its size there (m), in what the fingers close on."""
    q = (np.asarray(points) - p) @ R
    x = q[(np.abs(q[:, 1]) < 0.045) & (q[:, 2] > -0.03) & (q[:, 2] < 0.012), 0]
    if len(x) < 15:
        return None
    lo, hi = np.percentile(x, (2, 98))
    return float(min(-lo, hi)), 0.5 * float(hi - lo)


def edges_last(poses, points, edge):
    """22/12/2026 (twin, box on the right palm: 7 mm of box beside the pads' middle, squeezed out by the closing; 7 grasps with 2-5 cm
    of box were in the same list): inside each hand-clearance tier, the grasps with less than edge (or 70 % of the half size, if
    smaller) of object beside the pads' middle go after the others; the order is otherwise kept, no grasp is removed."""
    def key(c):
        e = pad_edge(points, c['p'], c['R']) if c.get('kind') in ('box', 'across') else None
        return c['clear'] < HAND_PREFER, e is not None and e[0] < min(edge, 0.7 * e[1])
    return sorted(poses, key=key)


def deepest(ordered, depth, clear_min):
    """22/12/2026 night (twin, 439 closings: the object covered by the fingertips for < 1 cm held 43 %, 1-1.5 cm 74 %, >= 2 cm 93 %; the
    published grasps covered 2.4 cm in the median, the shallowest depth of the list: the farthest from the hand comes first, and the unique
    shortlist then drops its deeper twins 8 mm away): a grasp shallower than depth is preceded by its own deeper twin (same approach, closing
    and place), the least deep one that reaches depth, else the deepest, if at least clear_min from the hand. No grasp is removed."""
    if not ordered:
        return ordered
    P, R = np.array([c['p'] for c in ordered]), np.array([c['R'] for c in ordered])
    D, K = np.array([c['depth'] for c in ordered]), np.array([c['clear'] for c in ordered])
    out, used = [], set()
    for i, c in enumerate(ordered):
        if c.get('kind') in ('box', 'across') and D[i] < depth - 1e-4:
            v = P - P[i]
            along = v @ R[i][:, 2]
            twin = ((along > 0.001) & (np.linalg.norm(v - along[:, None] * R[i][:, 2], axis=1) < 0.004) & (K >= clear_min) & (D > D[i])
                    & (np.abs(R - R[i]).max(axis=(1, 2)) < 1e-6))
            j = np.flatnonzero(twin)
            if len(j):
                deep = j[D[j] >= depth - 1e-4]
                j = int(deep[np.argmin(D[deep])] if len(deep) else j[np.argmax(D[j])])
                if j not in used:
                    used.add(j)
                    out.append(ordered[j])
        if i not in used:
            used.add(i)
            out.append(c)
    return out


def lock_to_view(cloud, now, most=0.03, n=500, start=None):
    """23/12/2026 (twin, 57 decisions against the true object: the rules' cloud, the most complete view of the last 0.2 s moved by the TRACKED
    palm's motion, was 2 mm off sideways in the median and 10 mm at the 90th percentile; the view of the moment 0.4 and 0.9 mm): the shift
    that puts cloud on the points seen now (translation only, trimmed nearest neighbours). None when there is too little to compare or it does
    not settle within most."""
    from scipy.spatial import cKDTree
    if cloud is None or now is None or len(cloud) < 40 or len(now) < 40:
        return None
    A, B = cloud[::max(1, len(cloud) // (2 * n))], now[::max(1, len(now) // n)]
    first = np.zeros(3) if start is None else np.asarray(start, float)
    tree, e = cKDTree(A), first.copy()
    for _ in range(60):
        d, i = tree.query(B - e)
        k = d <= np.percentile(d, 75)
        step = (B[k] - e - A[i[k]]).mean(0)
        e = e + step
        if np.linalg.norm(step) < 2e-5:
            break
    return e if np.linalg.norm(e - first) <= most and np.percentile(tree.query(B - e)[0], 75) < 0.006 else None


def recentre(p, R, views, least, smallest, most):
    """23/12/2026 (twin, known objects: 56 % of the lost trials began with an open finger on the object, the grasp about 1 cm off its middle:
    decided on one partial view, then frozen): how far [m] along the closing the middle of what the last views saw between the fingers is from
    the grasp. Each view gives its two sides, down to the fingertips; the sides are taken wide (20th and 80th percentile over the views), as a
    view can miss a part, not add one. 0 = leave it: seen by fewer than least views, less than smallest, more than most, or too wide."""
    S = []
    for P in views:
        q = (P - p) @ R
        k = (np.abs(q[:, 0]) < 0.0105) & (q[:, 2] <= 0.012) & (np.abs(q[:, 1]) < 0.075)
        if k.sum() >= 6:
            S.append((q[k, 1].min(), q[k, 1].max()))
    if len(S) < least:
        return 0.0
    lo, hi = np.percentile([a for a, _ in S], 20), np.percentile([b for _, b in S], 80)
    c = 0.5 * float(lo + hi)
    return c if smallest < abs(c) <= most and hi - lo <= MAX_OPEN else 0.0


def still_shift(ref, now, last, dpalm, still=0.003, hand=0.03):
    """23/12/2026 (twin, 333 frames after a decision: the object had moved 0.3 cm in the median, 0.95 at the 90th percentile, the shift given
    to the decided grasps was 1.39 and 2.63 cm off: it started from the tracked palm, 1.5 cm of noise, and the nearest neighbours of a smooth
    surface do not bring it back): (shift, seen). From the last shift, not from the palm; changed only when the points seen now show more
    than still; the palm (dpalm: its motion since the last registered shift) counts from hand on: first as another start for the points,
    alone only when nothing is seen."""
    moved = float(np.linalg.norm(dpalm)) > hand
    e = lock_to_view(ref, now, start=last)
    if e is None and moved:
        e = lock_to_view(ref, now, start=last + dpalm)
    if e is not None:
        return (e if np.linalg.norm(e - last) > still else last), True
    return (last + dpalm if moved else last), False


def rule_motion_cost(poses):
    """Pairwise displacement of the pad, standoff and open jaws, in cm.
    Symmetric jaws give the same cost. Camera clearance is checked separately.
    """
    p = np.array([c['p'] for c in poses])
    R = np.array([c['R'] for c in poses])

    def distance(x):
        return np.linalg.norm(x[:, None] - x[None, :], axis=2)

    y = R[:, :, 1]
    jaw = .04 * np.minimum(distance(y), np.linalg.norm(y[:, None] + y[None, :], axis=2))
    motion = 100. * (distance(p) + distance(p - .075 * R[:, :, 2]) + jaw)
    return motion, np.array([c['clear'] < HAND_PREFER for c in poses])


def good_first(ids, scores, judged, rule_count, good, anyone=False, rules_first=False):
    """23/12/2026: the accepted grasps with the rules' ones judged at least `good` first (anyone: then the others judged so, then the rest;
    rules_first: then the rest of the rules' own, then the others), the order kept within each group; the published score never rises down
    the list (as accepted_grasps)."""
    def group(i):
        rule, fine = i < rule_count, judged[i] >= good
        if rules_first:
            return (0 if rule else 2) + (not fine)
        return (0 if rule else 1 if anyone else 2) if fine else 2
    out = sorted(ids, key=group)
    return out, np.minimum.accumulate(np.asarray(scores, float)[out]) - 1e-5 * np.arange(len(out))


def accepted_grasps(scores, minimum, rule_count, previous=None, quality_weight=0., motion_cost=None, motion_weight=0.):
    """Keep the previous rule only while valid. Sampled poses have no stable index across views."""
    q = np.asarray(scores, dtype=float)
    accepted = np.flatnonzero(np.isfinite(q) & (q >= minimum)).tolist()
    if motion_cost is not None and motion_weight > 0. and previous is not None and 0 <= previous < rule_count:
        # Prefer nearby alternatives within the same clearance tier if the
        # published rule fails GQ5 or one of the later live checks.
        motion, close = motion_cost
        accepted.sort(key=lambda i: (0, close[i], i - quality_weight * q[i] + motion_weight * motion[previous, i])
                      if i < rule_count else (1, False, i))
    elif quality_weight > 0.:
        # Only reorder geometric candidates. Preserve the fallback order and
        # keep a valid published grasp ahead of any new preference.
        accepted.sort(key=lambda i: (0, i - quality_weight * q[i]) if i < rule_count else (1, i))
    if previous is not None and previous < rule_count and previous in accepted:
        accepted.remove(previous)
        accepted.insert(0, previous)
    # Downstream sorts descending by score. Preserve the rules' order without raising any score.
    ranked = np.minimum.accumulate(q[accepted]) - 1e-5 * np.arange(len(accepted))
    return accepted, ranked
