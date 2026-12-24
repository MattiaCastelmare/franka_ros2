"""2/12/2026: the ways a person offers an object, on the VISIBLE hand of the twin's person (the MakeHuman palm skin and the phalanges of
twin_body.fingers), from the user's reference pictures (~/Pictures/Screenshots, 2/12 10:49-10:51):

  palm   (stones on the open hand)       the palm up, the fingers straight, the object resting on the palm's skin; the robot takes it
                                         from above. A container stands upright on it.
  pinch  (capsule between the tips)      the thumb's and the index's tips meet on the object (an "O"), the other fingers curled; the
                                         object all out of the hand, the palm towards the robot.
  end    (wooden bar)                    a long object lying along the fingers on the palm's side, its end on the palm, the fingers under
                                         it and the thumb over it; the rest out beyond the fingertips, towards the robot.
  fist   (marker)                        power grip, the object across the palm diagonally (from the little finger's base to between thumb
                                         and index), the thumb along it; the free part out forwards, towards the robot.
  A container (cup, can, bottle, glass) offered in the fist is upright: around its body (the cup's handle free, towards the robot) or,
  for the cup, by its handle (the user, 2/12: "a cup by its handle but upright, or leaving the handle free, but upright").

Hand frame (as twin_body / grasp_sim): x towards the fingers, z the palm's normal (palmar side), the RIGHT hand's thumb at -y; the left
hand is the right one mirrored across the xz plane (scene.offer_set). Geometry only (no MuJoCo): grasp_sim and the world compute the same.
The hand's orientation in the world (offer_frame) faces the robot: never the back of the hand towards it (the user, 2/12).
"""
import os

import os as _os
import numpy as np
import os as _os_fm, sys as _sys_fm
_sys_fm.path.insert(0, _os_fm.path.dirname(_os_fm.path.dirname(_os_fm.path.abspath(__file__))) if 'human' in __file__ else _os_fm.path.dirname(_os_fm.path.abspath(__file__)))
from fastmath import fcross, fnorm  # noqa: E402  9/12: fast 3-vector cross / norm (fastmath.py)
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
SKIN_NPZ = os.path.join(HERE, 'skin', 'mh_skin.npz')
CLEAR = 0.0015   # the gap left between the object and the palm's skin [m]
POSES = ('palm', 'cupped', 'pinch', 'end', 'fist')
FLAT_OUT = False   # 4/12: flat objects offered sticking out past the fingertips (bench sets *_2); the twin keeps False
PINCH_OUT = np.array([np.sin(np.radians(30)), -np.cos(np.radians(30)), 0.0])   # right hand: out past the thumb, a little forwards

# containers: their own +z is up (the opening, the cap): always held upright
UPRIGHT = {'cup', 'can', 'bottle', 'u_jar', 'w_glass', 'u_bowl', 'w_deodorant', 'u_glue', 'u_spray'}
HANDLE = {'cup': dict(axis_x=0.077, bar_r=0.006)}
# 2/12, 13:20 (the user: "offer the screwdriver by its metal, the handle free for the robot"): objects held by one given end along their
# own z: -1 = the end at their -z (the screwdriver's shaft tip, scene: the shaft along -z), and the thinnest section they may be held by
HOLD_BY = {'screwdriver': dict(end=-1, min_w=0.004),
           # 12/12 (the user: "the bottle with a part sticking out, so it can take it"): its bottom in the palm, the neck out
           'bottle': dict(end=-1, min_w=0.010, max_w=0.065)}
# 12/12/2026 (the user, on the twin's watch offers "completely impossible, the hand reversed"; the watch fell back to the old capsule
# hand's placement: its 4 cm case is too wide for the pinch): the watch "on the 4 fingers, the thumb over one end holding it, the other
# end free" and the bottle the same way = the 'end' pose; END_MIN_LEN: their own minimum length, END_LYING: containers laid down in it
END_MIN_LEN = {'watch': 0.10}
# 12/12 (the user, after RS: the gripper touched the fingers on all 4 watch offers, up to 69 N: "make the watch stick out more from the
# fingers"): how far past the fingertips [m] in the 'onfingers' pose (the case, its middle, out of the hand)
ONFINGERS_OUT = {'watch': 0.065}
END_LYING = {'bottle'}   # the cup's handle bar: at object x = r + 0.027 (scene._cup_parts), along its z

# each pose's finger curls [rad] (MCP, PIP, DIP), the maxima twin_body.fingers closes to (each phalanx stopped by the object), and the
# grip twin_body uses ('support': a slight curl under the object; 'side': closing until it touches)
FINGER_CURLS = {
    'palm': dict(grip='support', curls={f: (0.10, 0.12, 0.08) for f in ('index', 'middle', 'ring', 'little')}),
    # 2/12, 15:30 (the user: "the ball also on a cupped hand, held from below, the thumb on one side and the other fingers on the other"):
    # the fingers curl up the object's sides, stopped by it; only its lower part: the upper half free for the gripper
    'cupped': dict(grip='side', curls={f: (0.55, 0.75, 0.55) for f in ('index', 'middle', 'ring', 'little')}),
    'pinch': dict(grip='side', curls={'index': (0.75, 1.05, 0.65), 'middle': (0.95, 1.25, 0.85), 'ring': (1.15, 1.45, 0.95),
                                      'little': (1.05, 1.35, 0.85)}),
    'end': dict(grip='side', curls={f: (1.10, 1.20, 0.80) for f in ('index', 'middle', 'ring', 'little')}),   # under the bar
    'fist': dict(grip='side', curls={f: (1.45, 1.75, 1.10) for f in ('index', 'middle', 'ring', 'little')}),
    # 12/12 (the user): the object lying on the 4 nearly straight fingers, the thumb over its near end, the far end out past the tips
    'onfingers': dict(grip='support', curls={f: (0.12, 0.14, 0.08) for f in ('index', 'middle', 'ring', 'little')}),
}
# 12/12 (the user: "the bottle also by its neck, the neck closed in the hand and the base free, or the base closed in the hand, the neck
# and the middle free"): the fist of the marker on one given end of the object's own z: +1 = its +z end (the bottle's neck), -1 = its -z
# end (the base); a container held so is not kept upright
FIST_END = {'fist_neck': 1, 'fist_base': -1}
FIST_END_MAX_W = {'fist_neck': 0.05, 'fist_base': 0.08}   # _end_section's width = 2 x the largest radius: 7.4 for the 6 cm base
FINGER_CURLS.update({k: FINGER_CURLS['fist'] for k in FIST_END})
POSES_ALL = POSES + ('onfingers',) + tuple(FIST_END)   # 12/12: only on request (GRASP_SIM_MODE_FOR), not in the offer plans
TIPS_X = 0.12                        # the open hand's fingertips along x [m] (as FLAT_OUT)


def _quat_matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


_PALM = None


def palm_skin():
    """The right hand's palm skin vertices (weight > 0.6 on the palm bone 'hr'), in the hand frame (twin_body.skin_hands puts that bone at
    the hand's pose), and a KD-tree on their (x, y)."""
    global _PALM
    if _PALM is None:
        z = np.load(SKIN_NPZ, allow_pickle=True)
        w = np.asarray(z['w_hr'], float)
        V = (np.asarray(z['verts'], float)[np.asarray(z['v_hr'])[w > 0.6]] - np.asarray(z['bp_hr'], float)) \
            @ _quat_matrix(np.asarray(z['bq_hr'], float))
        _PALM = (V, cKDTree(V[:, :2]))
    return _PALM


def palm_top(xy, r=0.008):
    """The palm skin's palmar surface (+z) over each (x, y) of xy (N x 2): the highest skin vertex within r; -inf off the palm."""
    V, tree = palm_skin()
    out = np.full(len(xy), -np.inf)
    for i, nn in enumerate(tree.query_ball_point(np.asarray(xy, float), r)):
        if nn:
            out[i] = V[nn, 2].max()
    return out


def settle(V, R, t):
    """t moved along the palm's normal so that the object's points over the palm rest on its skin (CLEAR above, never inside)."""
    Pw = V @ R.T + t
    top = palm_top(Pw[:, :2])
    over = np.isfinite(top)
    if over.any():
        t = t.copy()
        t[2] -= float((Pw[over, 2] - top[over]).min()) - CLEAR
    return t


def clear_of_palm(V, R, t):
    """t raised only as much as needed for no point to be inside the palm's skin."""
    Pw = V @ R.T + t
    top = palm_top(Pw[:, :2])
    need = (top + CLEAR - Pw[:, 2])[np.isfinite(top)]
    if len(need) and need.max() > 0:
        t = t.copy()
        t[2] += float(need.max())
    return t


# ------------------------------------------------------------ the visible fingers (twin_body.fingers geometry, right hand)
HL = 0.19
FINGERS = {'index': (0.027, [0.245, 0.143, 0.097]), 'middle': (0.009, [0.266, 0.170, 0.108]),
           'ring': (-0.009, [0.244, 0.165, 0.107]), 'little': (-0.026, [0.204, 0.117, 0.093])}


def finger_chain(name, curl):
    """The right hand's finger joints (4 x 3) for the MCP / PIP / DIP curls [rad]: knuckle 2 cm ahead of the palm centre, the right
    hand's fingers at -y (twin_body.fingers), curling from +x towards +z. Also the last phalanx's total angle."""
    y, ratios = FINGERS[name]
    p = np.array([0.02, -y, 0.0])
    pts, a = [p], 0.0
    for k in range(3):
        a += curl[k]
        p = p + ratios[k] * HL * np.array([np.cos(a), 0.0, np.sin(a)])
        pts.append(p)
    return np.array(pts), a


def pinch_point(r_obj=0.008):
    """The centre of an object of radius r_obj held at the index's tip (the pinch pose, a little less curled than its maximum: the object
    stops it): the distal pad 2/3 along the last phalanx, then the pad's skin (~7 mm) and the object's radius along the pad's normal."""
    P, a = finger_chain('index', (0.60, 0.85, 0.50))
    pad = P[2] + 0.66 * (P[3] - P[2])
    n = np.array([-np.sin(a), 0.0, np.cos(a)])          # the distal pad faces back towards the palm
    return pad + (0.007 + r_obj) * n


# ------------------------------------------------------------ helpers
def _axes(V):
    c = V.mean(0)
    _, Ev = np.linalg.eigh(np.cov((V - c).T))
    return c, Ev, np.ptp((V - c) @ Ev, axis=0)


def _rot(axis, deg):
    a = np.radians(deg)
    axis = np.asarray(axis, float) / fnorm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * k + (1 - np.cos(a)) * k @ k


def _align(a_o, a_h, b_o, b_h):
    """The rotation (object -> hand) taking a_o exactly onto a_h and b_o as near b_h as possible."""
    def basis(a, b):
        a = np.asarray(a, float) / fnorm(a)
        b = np.asarray(b, float) - (np.asarray(b, float) @ a) * a
        if fnorm(b) < 1e-6:
            b = fcross(a, [1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else fcross(a, [0.0, 1.0, 0.0])
        b /= fnorm(b)
        return np.column_stack([a, b, fcross(a, b)])
    return basis(a_h, b_h) @ basis(a_o, b_o).T


def _end_section(V, c, la, s_at, half=0.012):
    """The object's thickness (largest extent across la) and centre within +-half of the axial position s_at."""
    s = (V - c) @ la
    near = V[np.abs(s - s_at) < half]
    if len(near) < 4:
        return None, None
    q = near - c - np.outer((near - c) @ la, la)
    centre = c + s_at * la + q.mean(0)
    w = np.max(fnorm(q - q.mean(0), axis=1)) * 2.0
    return w, centre


# ------------------------------------------------------------ the placements
def place(name, pose, V, rng):
    """dict(posture, palm, t, R, grip, pose) of the object (its surface points V, object frame) held in the RIGHT hand in this pose, in
    the hand frame, or None when the object does not suit it. grip: where the thumb closes (hand frame) or None."""
    X, Y, Z = np.eye(3)
    upright = name in UPRIGHT
    c, Ev, ext = _axes(V)

    def out(post, palm, t, R, grip):
        return dict(posture=post, palm=palm, t=np.asarray(t, float), R=np.asarray(R, float),
                    grip=None if grip is None else np.asarray(grip, float), pose=pose)

    if pose == 'palm':                                   # the stones: resting on the open palm
        if upright:
            R = _rot(Z, rng.uniform(0, 360))             # standing: its +z along the palm's normal
        else:                                            # on its largest face, the long axis along the fingers +- 25 deg
            R = _rot(Z, rng.uniform(-25, 25)) @ _align(Ev[:, 0], Z, Ev[:, 2], X)
        P = (V - c) @ R.T
        if ext.max() > 0.20 or np.ptp(P[:, 2]) > (0.13 if upright else 0.08):
            return None
        t = np.array([-0.030 + rng.uniform(-0.006, 0.006), rng.uniform(-0.005, 0.005), 0.0]) - R @ c
        if FLAT_OUT and not upright and ext[0] <= 0.035 and ext[1] >= 2 * ext[0]:
            # 4/12 (the user: "offer it a little further forward, so that it sticks out"): a flat object (tablet, box, case)
            # handed forward, its front edge 2-4 cm past the fingertips (open palm: tips at x ~0.12 m), its centre of mass at
            # most 8 cm out (still over the fingers). Opt-in (FLAT_OUT, the bench's *_2 sets); off, the placement is as before
            front = float(P[:, 0].max())
            cx = min(0.12 + rng.uniform(0.02, 0.04) - front, 0.08)
            t = np.array([max(cx, -0.030) + rng.uniform(-0.004, 0.004), rng.uniform(-0.005, 0.005), 0.0]) - R @ c
        return out('flat', 'UP', settle(V, R, t), R, None)
    if pose in FIST_END:
        if ext[2] < 0.12:
            return None
        la = np.array([0.0, 0.0, 1.0])
        sd = -1.0 if FIST_END[pose] > 0 else 1.0          # s_back below = the held end
        s_ = (V - c) @ la
        s_back = s_.min() if sd > 0 else s_.max()
        w, g = _end_section(V, c, la, s_back + sd * 0.03, half=0.015)
        if w is None or not 0.008 <= w <= FIST_END_MAX_W[pose]:
            return None
        diag = np.array([0.79, -0.61, 0.0])
        R = _align(sd * la, diag, Ev[:, 0], Z)
        gp = np.array([-0.005, 0.0, 0.0])
        gp[2] = float(palm_top(gp[None, :2])[0]) + 0.5 * w + CLEAR
        t = clear_of_palm(V, R, gp - R @ g)
        thumb = R @ (g + sd * 0.035 * la) + t + np.array([0.0, 0.0, 0.5 * w])
        return out('power', 'SIDE', t, R, thumb)
    if pose == 'onfingers':
        # 12/12/2026 (the user: "the watch on the 4 fingers of the palm, the thumb over it holding one end, the other end free; leave a part
        # of it sticking out so the robot can take it; the same for the bottle"): palm up, the long axis along the fingers, the near end
        # on the palm under the thumb, the far end 3.5 cm past the fingertips (6 cm for objects longer than 15 cm: the bottle's neck)
        if ext[2] < 0.08 or ext[1] > 0.07:
            return None
        la = Ev[:, 2]
        sd = float(rng.choice([-1.0, 1.0]))
        hb = HOLD_BY.get(name)
        if hb is not None:                                # its given end on the palm
            la, sd = np.array([0.0, 0.0, 1.0]), (1.0 if hb['end'] < 0 else -1.0)
        R = _align(sd * la, X, Ev[:, 0], Z)               # the near end (lowest along sd * la) towards the wrist, flat face down
        P = (V - c) @ R.T
        out_m = ONFINGERS_OUT.get(name, 0.06 if ext[2] > 0.15 else 0.035)
        t = np.array([TIPS_X + out_m - float(P[:, 0].max()), rng.uniform(-0.004, 0.004), 0.0]) - R @ c
        t = settle(V, R, t)
        # the fingers are not in palm_skin: over them the object rests at least at the skin's height at their base (x 2-5 cm)
        gx, gy = np.meshgrid(np.linspace(0.02, 0.05, 4), np.linspace(-0.03, 0.03, 7))
        zb = palm_top(np.c_[gx.ravel(), gy.ravel()])
        zb = float(zb[np.isfinite(zb)].max()) if np.isfinite(zb).any() else 0.0
        low = float((V @ R.T + t)[:, 2].min())
        if low < zb + CLEAR:
            t = t + np.array([0.0, 0.0, zb + CLEAR - low])
        Pw = V @ R.T + t
        near = Pw[Pw[:, 0] < Pw[:, 0].min() + 0.025]
        grip = near.mean(0)
        grip[2] = float(near[:, 2].max())                 # the thumb on its top, at the near end
        return out('flat', 'UP', t, R, grip)
    if pose == 'cupped':                                 # the ball in a cupped hand, from below
        if ext.max() > 0.14:
            return None
        if upright:
            R = _rot(Z, rng.uniform(0, 360))
        elif ext[2] - ext[0] < 0.01:                     # round: any way up
            R = _rot(Z, rng.uniform(0, 360))
        else:                                            # its long axis across the palm (the fingers and the thumb on its sides)
            R = _rot(Z, rng.uniform(-15, 15)) @ _align(Ev[:, 0], Z, Ev[:, 2], Y)
        P = (V - c) @ R.T
        h = float(np.ptp(P[:, 2]))
        if h > 0.13:
            return None
        t = np.array([-0.012, 0.0, 0.0]) - R @ c        # nearer the fingers' base than on the flat palm: the fingers can wrap it
        t = settle(V, R, t)
        Pw = V @ R.T + t
        # the thumb on its radial side (-y for the right hand), a third of its height up
        side_pts = Pw[Pw[:, 1] < np.percentile(Pw[:, 1], 5)]
        grip = side_pts.mean(0) if len(side_pts) else Pw.mean(0)
        grip[2] = float(Pw[:, 2].min() + 0.33 * h)
        return out('cup', 'UP', t, R, grip)
    if pose == 'pinch':                                  # the capsule: between the thumb's and the index's tips
        if upright or ext[1] > 0.035:
            return None
        if ext[2] <= 0.06:                               # a small object: held by its middle
            g, la, w = c, Ev[:, 2], ext[1]
        else:                                            # a thin long one: by one end (its last 1.5 cm), the rest out
            la = Ev[:, 2]
            sd = float(rng.choice([-1.0, 1.0]))
            if name in HOLD_BY:                          # its given end in the pinch
                la, sd = np.array([0.0, 0.0, 1.0]), (-1.0 if HOLD_BY[name]['end'] < 0 else 1.0)
            s = (V - c) @ la
            s_at = (s.max() if sd > 0 else s.min()) - sd * 0.015
            w, g = _end_section(V, c, la, s_at)
            if w is None or w > 0.03:
                return None
            la = -sd * la                                 # pointing out of the pinch
        pp = pinch_point(0.5 * w)
        # as the capsule of the user's picture: squeezed between the two pads, its long axis out SIDEWAYS past the thumb (-y for the
        # right hand) and 30 deg towards the fingertips, so the other fingers curl free under it (along the fingers they all met it)
        out_dir = PINCH_OUT
        R = _align(la, out_dir, Ev[:, 0], Z)
        t = clear_of_palm(V, R, pp - R @ g)
        return out('pinch', 'SIDE', t, R, R @ g + t)
    if pose == 'end':
        # the wooden bar of the user's picture: its end in the palm, the bar ACROSS the fingers diagonally (from the little finger's base
        # out between thumb and index, as the marker in the fist) and out beyond them, the fingers curled under it, the thumb over it;
        # the hand supinated (palm up, offer_frame / POSE_ANGLES). 2/12, 15:00: before, the bar lay along straight fingers on an open
        # hand (the fingers met it at once and could not curl)
        if (upright and name not in END_LYING) or ext[2] < END_MIN_LEN.get(name, 0.13):   # 2/12, 15:30 (the user): the hand on one end, at most half the object: the robot takes the rest
            return None
        la = Ev[:, 2]
        sd = float(rng.choice([-1.0, 1.0]))
        hb = HOLD_BY.get(name)
        if hb is not None:                                # by its given end: la its own z, that end in the palm
            la, sd = np.array([0.0, 0.0, 1.0]), (1.0 if hb['end'] < 0 else -1.0)
        s_ = (V - c) @ la
        s_back = s_.min() if sd > 0 else s_.max()        # the end in the palm
        w, g = _end_section(V, c, la, s_back + sd * 0.03, half=0.015)
        if w is None or not (hb['min_w'] if hb else 0.010) <= w <= (hb.get('max_w', 0.06) if hb else 0.06):
            return None
        diag = np.array([0.79, -0.61, 0.0])
        R = _align(sd * la, diag, Ev[:, 0], Z)
        gp = np.array([-0.012, 0.0, 0.0])
        gp[2] = float(palm_top(gp[None, :2])[0]) + 0.5 * w + CLEAR
        t = clear_of_palm(V, R, gp - R @ g)
        thumb = R @ (g + sd * 0.045 * la) + t + np.array([0.0, 0.0, 0.5 * w])   # the thumb on its top, towards the free part
        return out('power', 'SIDE', t, R, thumb)
    if pose == 'fist':
        if upright:                                      # a container upright in the fist (the thumb exactly up: offer_frame)
            zl = -Y                                       # its +z up = the right thumb's side
            # 10/12/2026 (the user's screenshots 12:06-12:07: the hand round the cup's body, the gripper closing on the rim stopped at
            # 41-46 mm by the person's fingers, then the cup slipped out on the lift, 4/4): a cup is offered by its HANDLE, the body
            # and the rim free for the gripper
            if name in HANDLE and rng.uniform() < 1.0:   # by the handle: the bar in the fist (the draw kept: same random sequence)
                xl = -Z
                R = np.column_stack([xl, fcross(zl, xl), zl])
                gp = np.array([0.012, 0.0, 0.0])
                gp[2] = float(palm_top(gp[None, :2])[0]) + HANDLE[name]['bar_r'] + CLEAR
                t = gp - R @ np.array([HANDLE[name]['axis_x'], 0.0, 0.0])
                # 10/12/2026 (the user, screenshot 12:28:56: "the thumb in a super unnatural position", it reached past the bar into the
                # cup): the thumb on TOP of the handle (the bar's upper end, 2.2 cm + 0.6 cm up the cup's axis), as one holds a mug
                return out('power', 'SIDE', t, R, gp + 0.032 * zl - 0.015 * Z)   # 10/12 13:35: + back towards the palm, not over the rim
            xl = Z                                        # around the body: the handle (if any) away from the palm, out to the robot
            R = np.column_stack([xl, fcross(zl, xl), zl])
            body = V[np.abs(V[:, 0]) < 0.06] if name in HANDLE else V
            r_g = 0.5 * float(np.ptp(body[:, 1]))
            if r_g > 0.055:   # a hand wraps a mug or a can (5 cm radius), not a jar
                return None
            zc = float(np.percentile(V[:, 2], 35))         # below its middle, as a glass
            gp = np.array([0.0, 0.0, 0.0])
            gp[2] = float(palm_top(gp[None, :2])[0]) + r_g + CLEAR
            t = clear_of_palm(V, R, gp - R @ np.array([0.0, 0.0, zc]))
            return out('power', 'SIDE', t, R, gp)
        if ext[2] < 0.09:                                # the marker: across the palm diagonally, out between thumb and index
            return None
        la = Ev[:, 2]
        sd = float(rng.choice([-1.0, 1.0]))
        hb = HOLD_BY.get(name)
        if hb is not None:
            la, sd = np.array([0.0, 0.0, 1.0]), (1.0 if hb['end'] < 0 else -1.0)
        s = (V - c) @ la
        s_back = s.min() if sd > 0 else s.max()          # the end hidden in the fist
        if ext[2] < 0.12:   # 2/12, 15:30: the fist on at most half the object
            return None
        w, g = _end_section(V, c, la, s_back + sd * 0.03, half=0.015)
        if w is None or not (hb['min_w'] if hb else 0.008) <= w <= 0.05:
            return None
        diag = np.array([0.79, -0.61, 0.0])               # from the little finger's base to the thumb-index web (right hand)
        R = _align(sd * la, diag, Ev[:, 0], Z)
        gp = np.array([-0.005, 0.0, 0.0])
        gp[2] = float(palm_top(gp[None, :2])[0]) + 0.5 * w + CLEAR
        t = clear_of_palm(V, R, gp - R @ g)
        thumb = R @ (g + sd * 0.035 * la) + t + np.array([0.0, 0.0, 0.5 * w])   # the thumb along it, on its top
        return out('power', 'SIDE', t, R, thumb)
    return None


# ------------------------------------------------------------ the hand's orientation: anatomical, facing the robot
# the forearm and wrist ranges [deg] the search stays in (twin_body.WRIST_ROM: supination 75 there; the palm-up offer of the user's
# picture needs ~85-90, the normal active supination: AAOS 80-90, Morrey 1981 0-85)
ROM = dict(sup=88.0, pron=65.0, flex=54.0, ext=60.0, radial=17.0, ulnar=30.0)
# per pose: (supination range, flexion range) [deg]; the deviation is searched over its whole range
POSE_ANGLES = {'palm': ((78, 88), (-10, 10)), 'cupped': ((78, 88), (-10, 10)), 'onfingers': ((78, 88), (-10, 10)), 'end': ((70, 88), (-15, 10)), 'fist': ((-5, 20), (-15, 5)),
               'pinch': ((5, 30), (-25, 0)), 'cup': ((-5, 15), (-10, 10)), 'plate': ((20, 88), (-40, 30)), 'nfist': ((-10, 80), (-30, 20))}
FIST_DEG = 55.0   # natural.FIST_DEG


def hinge(sh, el, wr, fwd=None):
    """The elbow's flexion axis (twin_body.wrist_angles: upper arm x forearm). 2/12, 12:20: with the elbow nearly straight that cross
    product vanishes and flips (a "supination of 88 deg" then turned the palm to the person, not up): blended, below 30 deg of flexion,
    into the person's right (fwd x up: the axis of the twin's arm, raised in the sagittal plane only)."""
    a = (wr - el) / max(float(fnorm(wr - el)), 1e-9)
    u = (el - sh) / max(float(fnorm(el - sh)), 1e-9)
    h = fcross(u, a)
    s_ = float(fnorm(h))
    if fwd is not None:
        f = np.r_[np.asarray(fwd, float)[:2], 0.0]
        ref = fcross(f / max(fnorm(f), 1e-9), [0.0, 0.0, 1.0])
        ref = ref - (ref @ a) * a
        if fnorm(ref) > 1e-6:
            ref /= fnorm(ref)
            hu = h / max(s_, 1e-9)
            # 2/12, 13:30: the raw cross product IS the anatomical hinge whenever the elbow is bent (an elbow flexes one way only): it is
            # kept as it is, and the reference is turned to agree with it (turning the hinge to the person's right flipped it at every
            # pose when the forearm pointed inwards, at the chest, where the true hinge is not lateral: the palm turned 180 deg)
            if hu @ ref < -0.5 and s_ > 0.25:   # only a clear, well-defined hinge turns the reference (an arm nearly straight: noise)
                ref = -ref
            w = float(np.clip(s_ / 0.5, 0.0, 1.0))          # sin(30 deg) = 0.5: below 30 deg of flexion, more and more the reference
            h = w * hu + (1.0 - w) * ref
            s_ = float(fnorm(h))
    if s_ < 1e-9:
        h = fcross(a, [0.0, 0.0, 1.0])
        s_ = float(fnorm(h))
    return h / s_


def hand_from_angles(sh, el, wr, side, sup, flex, dev, fwd=None):
    """The hand frame for these anatomical angles, exact: the projection construction (_hand_from_angles) turns them by 2-4 deg when
    supination, flexion and deviation are all large; a few corrections make angles_of(result) equal to them (so a hand within the ranges
    measures within the ranges)."""
    goal = np.array([sup, flex, dev], float)
    cmd = goal.copy()
    R = _hand_from_angles(sh, el, wr, side, *cmd, fwd=fwd)
    for _ in range(4):
        err = goal - np.array(angles_of(sh, el, wr, side, R, fwd))
        err[0] = ((err[0] + 180.0) % 360.0) - 180.0
        if np.abs(err).max() < 0.2:
            break
        cmd = cmd + err
        R = _hand_from_angles(sh, el, wr, side, *cmd, fwd=fwd)
    return R


def _hand_from_angles(sh, el, wr, side, sup, flex, dev, fwd=None):
    """The hand frame (x fingers, z palm normal) on the forearm el -> wr (upper arm from sh) for the anatomical angles [deg]: forearm
    supination (+) / pronation (-) from the mid position (thumb up, palm medial), wrist flexion (+, towards the palm) / extension,
    radial (+) / ulnar deviation; the same convention as twin_body.wrist_angles."""
    sg = 1.0 if side == 'r' else -1.0
    a = (wr - el) / max(float(fnorm(wr - el)), 1e-9)
    h = hinge(sh, el, wr, fwd)
    n0 = -sg * h
    npj = _rot(a, np.degrees(sg * np.radians(sup))) @ n0
    rad = sg * fcross(a, npj)
    x = a + np.tan(np.radians(flex)) * npj + np.tan(np.radians(dev)) * rad
    x /= fnorm(x)
    z = npj - (npj @ x) * x
    z /= fnorm(z)
    return np.column_stack([x, fcross(z, x), z])


def angles_of(sh, el, wr, side, R, fwd=None):
    """The inverse of hand_from_angles (the same robust hinge): (supination, flexion, deviation) [deg] of the hand frame R."""
    sg = 1.0 if side == 'r' else -1.0
    a = (wr - el) / max(float(fnorm(wr - el)), 1e-9)
    n0 = -sg * hinge(sh, el, wr, fwd)
    z, x = R[:, 2], R[:, 0]
    npj = z - (a @ z) * a
    npj /= max(float(fnorm(npj)), 1e-9)
    sup = sg * np.degrees(np.arctan2(fcross(n0, npj) @ a, n0 @ npj))
    rad = sg * fcross(a, npj)
    xa = float(a @ x)
    return (float(sup), float(np.degrees(np.arctan2(npj @ x, xa))), float(np.degrees(np.arctan2(rad @ x, xa))))


def clip_angles(ang):
    return (float(np.clip(ang[0], -ROM['pron'], ROM['sup'])), float(np.clip(ang[1], -ROM['ext'], ROM['flex'])),
            float(np.clip(ang[2], -ROM['ulnar'], ROM['radial'])))


def step_angles(cur, goal, step=1.5):
    """cur moved towards goal by at most step [deg] per angle (the supination the short way round)."""
    d0 = ((goal[0] - cur[0] + 180.0) % 360.0) - 180.0
    d = (d0, goal[1] - cur[1], goal[2] - cur[2])
    return tuple(float(c + np.clip(v, -step, step)) for c, v in zip(cur, d))


# 19/12 (GRASP_SIM_PRESENT=1): since 10/12 the person faces across the table, the robot on the person's left; the hand was still
# turned towards the person's forward, so every left-hand fist / pinch showed the robot the BACK of the hand with the object behind it
# (palm normal . robot -0.9; the right hand +0.99). As a giver turns the object to present it to the receiver (Strabala et al. 2013),
# the pose is now solved towards the robot (the wrist -> the FR3's base, horizontal), the forearm free to supinate within its ROM; a
# container upright in a vertical fist (pose_cost), what is left of the tilt taken off by the world (keep_upright)
PRESENT = os.environ.get('GRASP_SIM_PRESENT', '0') == '1'


def present_to(wr, fwd, side='l'):
    """The direction the pose presents the object to: the robot's base (the origin) from the wrist with PRESENT, else fwd. Only the
    left hand (the robot is on the person's left): the right hand's palm already faces the robot (palm normal . robot +0.99)."""
    if not PRESENT or side != 'l':
        return fwd
    t = -np.asarray(wr, float)[:2]
    n = float(np.hypot(t[0], t[1]))
    return t / n if n > 1e-6 else fwd


def known_pose(pose):
    return pose in POSES_ALL or str(pose).startswith(('plate', 'nfist'))


def _angles(key):
    (s0, s1), fl = POSE_ANGLES[key]
    if PRESENT and key in ('fist', 'pinch', 'cup'):
        s1 = ROM['sup']
    return (s0, s1), fl


def pose_cost(pose, side, R, fwd, upright=False, to=None):
    """How far [deg] the hand frame R is from what the pose is for, facing the robot (fwd: horizontal, towards it):
      palm   the palm's normal up, a little towards the robot (8 deg);
      end    the bar (along the fingers, 12 deg towards the palm's side) pointing at the robot, 10 deg up;
      fist   the marker (across the fist, out between thumb and index) pointing at the robot, 15 deg up; a container: the thumb's
             axis vertical (upright), the palm towards the robot;
      pinch  the object out of the pinch (along the fingers, 30 deg to the palm's side) towards the robot, 25 deg up.
    The back of the hand towards the robot costs a lot."""
    if pose in FIST_END:   # 12/12: as the marker's fist
        pose, upright = 'fist', False
    if to is not None:
        fwd = to   # 23/12: a container keeps the fist's axis vertical, as the right hand does. Presented as the marker (19/12), the left fist was
        # 36-53 deg off the cup it holds (60 deg at the closing; the right one 3): the world straightened the cup inside the fingers
    up = np.array([0.0, 0.0, 1.0])
    f = np.r_[np.asarray(fwd, float)[:2], 0.0]
    f /= fnorm(f)
    sgy = -1.0 if side == 'r' else 1.0          # the thumb's side in the hand frame (y)
    x, y, z = R[:, 0], R[:, 1], R[:, 2]
    want = lambda el_deg: np.cos(np.radians(el_deg)) * f + np.sin(np.radians(el_deg)) * up
    ang = lambda u, v: float(np.degrees(np.arccos(np.clip(u @ v / max(fnorm(u) * fnorm(v), 1e-12), -1, 1))))

    def aim(l):   # the free part towards the robot (across +- 8 deg are the same to a person), anywhere between level and 40 deg up
        h = np.r_[l[:2], 0.0]
        return 0.7 * max(0.0, (ang(h, f) if fnorm(h) > 1e-6 else 90.0) - 8.0) + max(0.0, abs(90.0 - ang(l, up) - 20.0) - 20.0)
    if pose.startswith('plate'):   # 23/12, natural.py: the object's face up, its free end towards the robot and a little up (his cards: 23 deg, pen 17, stand 8)
        a = np.radians(float(pose[5:]))
        l, n = np.cos(a) * x + np.sin(a) * z, -np.sin(a) * x + np.cos(a) * z
        cost = aim(l) + 0.5 * max(0.0, ang(n, up) - 30.0)
    elif pose == 'nfist':          # the handle's free part at the robot, 15 deg up
        cost = aim(np.cos(np.radians(FIST_DEG)) * x + np.sin(np.radians(FIST_DEG)) * sgy * y)
        cost += 0.5 * max(0.0, 60.0 - ang(z, up))   # 24/12: a closed hand with the thumb up, not the palm (the left one lay a tool on its open side)
    elif pose == 'onfingers':   # 12/12: the palm level and the fingers (the part sticking out) towards the robot
        xh = np.r_[x[:2], 0.0]
        cost = ang(z, up) + 0.5 * (ang(xh, f) if fnorm(xh) > 1e-6 else 90.0)
    elif pose in ('palm', 'cupped'):
        cost = ang(z, up)   # 2/12, 14:00 (the user: "tilted, the cup would slide with real gravity"): the palm level
    elif pose == 'end':   # the bar (across the fingers, as the marker) at the robot, 15 deg up, the palm up-ish (POSE_ANGLES)
        cost = ang(0.79 * x + 0.61 * sgy * y, want(15))
    elif pose == 'fist' and upright:
        cost = ang(sgy * y, up) + 0.2 * max(0.0, ang(z, f) - 75.0)   # upright; the palm sideways is fine, not turned away
    elif pose == 'fist':
        cost = ang(0.79 * x + 0.61 * sgy * y, want(15))
    else:   # pinch: the object out past the thumb (PINCH_OUT, the left hand mirrored) towards the robot, 25 deg up
        cost = ang(PINCH_OUT[0] * x - PINCH_OUT[1] * sgy * y, want(25))
    return cost + 200.0 * max(0.0, float(-z @ f) - 0.3)


def _key(pose, upright):
    if pose in FIST_END:
        return 'fist'
    if str(pose).startswith('plate'):
        return 'plate'
    return 'cup' if (pose == 'fist' and upright) else pose


def _ease(pose):
    """Weight of the wrist's angles: 23/12, the natural grips use a comfortable wrist, not one at the end of its range."""
    return 0.10 if str(pose).startswith(('plate', 'nfist')) else 0.02


def solve_hand(pose, side, sh, el, wr, fwd, rng=None, upright=False, to=None):
    """The anatomical angles (supination, flexion, deviation) [deg] within ROM and the pose's own ranges that minimise pose_cost on this
    arm (a grid). Returns (R, angles)."""
    (s0, s1), (f0, f1) = _angles(_key(pose, upright))
    best, arg = None, None
    for sup in np.linspace(s0, s1, 5 if not PRESENT else 9):                  # a coarse grid (5 x 5 x 10), then local steps of 1.5 deg
        for fl in np.linspace(f0, f1, 5):
            for dv in np.linspace(-ROM['ulnar'], ROM['radial'], 10):
                c = pose_cost(pose, side, hand_from_angles(sh, el, wr, side, sup, fl, dv, fwd), fwd, upright, to) + _ease(pose) * (abs(dv) + abs(fl))
                if best is None or c < best:
                    best, arg = c, (float(sup), float(fl), float(dv))
    for _ in range(12):
        _, nxt = refine_hand(pose, side, sh, el, wr, fwd, arg, upright, step=1.5, to=to)
        if nxt == arg:
            break
        arg = nxt
    return hand_from_angles(sh, el, wr, side, *arg, fwd=fwd), arg


def refine_hand(pose, side, sh, el, wr, fwd, angles, upright=False, step=1.5, to=None):
    """One step of the angles from the previous ones (each at most `step` deg, within the ranges) towards a lower pose_cost on the arm
    as it is now: the hand follows what the pose is for while the arm moves, continuously (no jump). Returns (R, angles)."""
    (s0, s1), (f0, f1) = _angles(_key(pose, upright))
    lim = ((s0, s1), (f0, f1), (-ROM['ulnar'], ROM['radial']))
    best, arg = None, None
    for ds in (-step, 0.0, step):
        for df in (-step, 0.0, step):
            for dd in (-step, 0.0, step):
                a = tuple(float(np.clip(v + dv, lo, hi)) for v, dv, (lo, hi) in zip(angles, (ds, df, dd), lim))
                c = pose_cost(pose, side, hand_from_angles(sh, el, wr, side, *a, fwd=fwd), fwd, upright, to) + _ease(pose) * (abs(a[2]) + abs(a[1]))
                if best is None or c < best - 1e-6:
                    best, arg = c, a
    return hand_from_angles(sh, el, wr, side, *arg, fwd=fwd), arg


# ------------------------------------------------------------ the hand's orientation, facing the robot
def offer_frame(pose, side, fwd, rng, upright=False):
    """The hand frame in the world (x fingers, z palm normal; the right thumb at -y) for this pose, fwd = the person's forward
    (horizontal, towards the robot). The back of the hand never faces the robot. The left hand: its own mirror (sg)."""
    if pose in FIST_END:   # 12/12
        pose, upright = 'fist', False
    elif pose == 'onfingers':
        pose = 'palm'
    up = np.array([0.0, 0.0, 1.0])
    f = np.r_[np.asarray(fwd, float)[:2], 0.0]
    f /= fnorm(f)
    right = fcross(f, up)
    sg = 1.0 if side == 'r' else -1.0
    Zh = np.array([0.0, 0.0, 1.0])
    if pose == 'palm':        # the palm up, the fingers to the robot (a little outwards), fingertips 5-12 deg down (presented)
        x = _rot(up, sg * rng.uniform(-5, 15)) @ f
        R = np.column_stack([x, fcross(up, x), up])
        return _rot(R[:, 1], rng.uniform(5, 12)) @ R
    # the thumb-up hand: the right hand's -y up, the palm medial, the fingers forward
    R = np.column_stack([f, -sg * up, -sg * right])
    if pose == 'end':         # the bar: the palm half up (supinated 45-60 deg from thumb-up), the fingers to the robot
        return _rot(f, sg * rng.uniform(45, 60)) @ R
    R = _rot(up, -sg * rng.uniform(20, 35)) @ R          # the palm (and what it holds) turned towards the robot
    if pose == 'fist' and upright:
        return R                                         # the thumb exactly up: the container upright
    if pose == 'fist':        # the marker: the wrist a little ulnar so that the object points forwards, 10-20 deg up
        return R @ _rot(Zh, sg * rng.uniform(20, 28))
    if pose == 'pinch':       # the capsule: the fingers raised 35-45 deg (the pinch held up, towards the robot)
        return R @ _rot(Zh, -sg * rng.uniform(35, 45))
    return R
