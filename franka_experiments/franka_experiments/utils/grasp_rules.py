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
CAMERA = (-0.060, 0.0, -0.041)          # the D405's centre in the TCP frame (the twin's world sets it from its own mount)


def boxes(opening):
    """The gripper in the TCP frame (x, y closing, z approach) with the fingers that far apart: hand, fingers, D405."""
    f = 0.5 * opening + FINGER[1]
    return (((0.0, 0.0, -0.0725), (0.03, 0.10, 0.0275)), ((0.0, f, -0.0175), FINGER), ((0.0, -f, -0.0175), FINGER),
            (CAMERA, (0.021, 0.021, 0.0115)))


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


def hand_clearance(p, R, H, r, opening=0.08):
    """Smallest distance of the open gripper (hand, fingers, D405) from the hand's points, over the straight way in."""
    d = np.inf
    for b in BACK:
        Q = (H - (p - b * R[:, 2])) @ R
        for c, h in boxes(opening):
            e = np.abs(Q - np.array(c)) - np.array(h)
            d = min(d, float((np.linalg.norm(np.maximum(e, 0.0), axis=1) + np.minimum(e.max(1), 0.0) - r).min()))
    return d


def object_free(p, R, P, opening=0.08):
    """The gripper's hand and the D405 clear of the object at the grasp and coming in (8 mm: the screwdriver and the pen brushed the camera at 2), the open fingers beside it."""
    for b in (0.0, 0.03, 0.06, 0.09):
        Q = (P - (p - b * R[:, 2])) @ R
        for i, (c, h) in enumerate(boxes(opening)):
            e = np.abs(Q - np.array(c)) - np.array(h)
            if float(e.max(1).min()) < (0.008 if i in (0, 3) else -0.001):
                return False
    return True


def finger_margin(p, R, P, opening=0.08):
    """13/12/2026: the smallest gap [m] between the open fingers and the object over the straight way in (the last 9 cm): how far the
    grasp may be off before a finger lands on the object's edge (the twin's failures of the same offer: a finger pushing the object
    in the blind end of the descent). Negative: a finger in the object."""
    m = np.inf
    for b in (0.0, 0.03, 0.06, 0.09):
        Q = (P - (p - b * R[:, 2])) @ R
        for c, h in boxes(opening)[1:3]:
            e = np.abs(Q - np.array(c)) - np.array(h)
            m = min(m, float(e.max(1).min()))
    return m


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


def candidates(P, H, r, reach=False, preopen=True):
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
    if o is not None:
        u, R, rim = o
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
                    n = (np.abs(q @ tan) < 0.0105) & (np.abs(q @ rad - R) < 0.025) & (q @ u > -0.034)
                    if n.sum() < 6:
                        continue
                    w = float(np.ptp(q[n] @ rad))
                    p = rim + 0.5 * ((q[n] @ rad).max() + (q[n] @ rad).min()) * rad - 0.022 * u
                    add(P, ctr, p, a, np.cross(rad, a), rad, w, 0.022, H, r, reach, preopen, lean - 25.0, 'rim', w > 0.03, out)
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
    for tilt in TILTS:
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
    for c in out:
        c['min_ext'] = min(ext)
    return out


def cost(c, w=W):
    return (w['tilt'] * c['side'] / 90.0 + w['hand'] * max(0.0, 1.0 - c['clear'] / HAND_FAR) + w['middle'] * c['off'] / 0.08
            + w['width'] * c['width'] / MAX_OPEN + w.get('shallow', 0.0) * (1.0 - c['depth'] / 0.034)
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
    if R_now is not None:
        R_now = np.asarray(R_now, float)
        for c in C:
            c['turn'] = float(np.degrees(np.arccos(np.clip((np.trace(R_now.T @ c['R']) - 1.0) / 2.0, -1.0, 1.0))))
    if C and min(c['width'] for c in C) > 0.045:
        # 11/12 (the box taken 2.4 cm off its middle and dropped): 'wide' pushes to the thickness only where there is one to take
        w = dict(w, wide=0.0)
    return ranked(C, w)[0] if C else None


def ranked(C, w=W):
    """The candidates best first: those at least HAND_PREFER from the hand before the others (12/12, bench of the 6 sets, rules +
    evaluator: grasps chosen < 5 mm from the hand touched it in 60 % of the scenes, 5-10 mm in 14 %, over 1 cm 2.5 %; at 8 mm none
    of the 44 twin choices the user approved changes), then by cost."""
    return sorted(C, key=lambda c: (c['clear'] < HAND_PREFER, cost(c, w)))
