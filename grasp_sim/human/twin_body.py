"""26/11/2026 (the user: "I pushed the new simulator with the better man and better hands, here I still see the old one"): the body of
human_replay.py (25/11: the user's own bone lengths, skin, sweater, trousers, head with hair and face, rounded joints) put into the twin
(cell_sim.py) in place of the capsule person. The twin's person is SCRIPTED (only the palm pose, the torso point and the hand's state),
so the rest of the body is posed here, every step:
  - standing on the floor (z -0.9 in the base frame: the cabinet top is the robot base), facing `facing`;
  - the arm nearer to the palm reaches it: two-bone IK (upper arm 27 cm, forearm 24 cm, the user's of 25/11), the elbow down and out;
    a palm farther than the arm leans the upper body towards it (up to 15 deg at the hips), then the whole body steps;
  - the other arm hangs at the side, the legs straight, the head over the shoulders looking along `facing`;
  - the hand: a palm plate and five fingers of three phalanges (Buchholz 1992 proportions, as skeleton_fit.py), open, closed around the
    object, or a fist (the gesture's closed hand).
Every part is a mocap body: the camera processes of --realsense get the pose through the shared mocap array, as the rest of the scene.
"""
import os
import re

import numpy as np
THUMB_INPLANE_DEG = 10.0   # 10/12/2026: in a power grip the thumb's metacarpal at most this out of the palm's plane
THUMB_MCP_DEG = 30.0   # 10/12/2026: the thumb's proximal phalanx at most this off its metacarpal (was 60)
import os as _os_fm, sys as _sys_fm
_sys_fm.path.insert(0, _os_fm.path.dirname(_os_fm.path.dirname(_os_fm.path.abspath(__file__))) if 'human' in __file__ else _os_fm.path.dirname(_os_fm.path.abspath(__file__)))
from fastmath import fcross, fnorm  # noqa: E402  9/12: fast 3-vector cross / norm (fastmath.py)
from scipy.spatial.transform import Rotation

SKIN, SWEATER, TROUSERS, HAIR = '.86 .67 .55 1', '.16 .17 .21 1', '.80 .79 .74 1', '.18 .12 .08 1'
FLOOR = -0.9
L = dict(shoulder=0.175, torso=0.58, hip=0.11, upper=0.27, fore=0.24, thigh=0.44, shin=0.43, neck=0.12)
HL = 0.19   # hand length (wrist crease -> middle fingertip)
# per finger: (knuckle y in the palm frame, phalanx lengths); thumb apart (Buchholz, Armstrong & Goldstein 1992, fractions of HL)
FINGERS = {'index': (0.027, [0.245, 0.143, 0.097]), 'middle': (0.009, [0.266, 0.170, 0.108]),
           'ring': (-0.009, [0.244, 0.165, 0.107]), 'little': (-0.026, [0.204, 0.117, 0.093])}
THUMB = [0.251, 0.196, 0.158]
RAD = {0: 0.0098, 1: 0.0088, 2: 0.0080}   # phalanx radius: proximal, middle, distal
# curl per joint [rad] (MCP, PIP, DIP), bending towards the palm's normal (+z of the hand frame: the palm faces up when offering)
CURL = {'open': (0.10, 0.12, 0.08), 'hold': (0.75, 0.95, 0.60), 'fist': (1.45, 1.75, 1.10)}
CURL['point'] = CURL['fist']   # 27/11 "inspect there": the fist with the index straight (fingers(), below)
# the bones: (name, radius, colour, length). Fixed lengths, in the model: the camera processes of --realsense load their own copy of it
# and get only the mocap poses, so nothing is resized per step
# 26/11 (the user: "the arms, the face, the body, the shoulders and the legs more human"): the radii from the user's own widths on the D455
# depth of 171304 (body_girths.py -> body_measures.json, the left side, clothes included: upper arm 12.4 cm, forearm 8.9 at the elbow,
# thigh 17.3, neck 16), the limbs TAPERED as a body is: a capsule of the narrow end plus the muscle's ellipsoid (MUSCLE below)
LIMB = [('upper_arm_l', 0.047, SWEATER, L['upper']), ('forearm_l', 0.033, SWEATER, L['fore']),
        ('upper_arm_r', 0.047, SWEATER, L['upper']), ('forearm_r', 0.033, SWEATER, L['fore']),
        ('thigh_l', 0.066, TROUSERS, L['thigh']), ('shin_l', 0.044, TROUSERS, L['shin']),
        ('thigh_r', 0.066, TROUSERS, L['thigh']), ('shin_r', 0.044, TROUSERS, L['shin']),
        ('neck', 0.055, SKIN, L['neck']), ('hang_hand', 0.03, SKIN, 0.13)]
# the muscle of each limb, an ellipsoid in its bone body (z along the bone from the proximal joint, centred): (half sizes, z offset)
MUSCLE = {'upper_arm': ((0.055, 0.055, 0.095), -0.015),   # deltoid-biceps-triceps: 12 cm across the upper third
          'forearm': ((0.043, 0.040, 0.085), -0.045),     # the forearm's flexors / extensors near the elbow, the wrist slim
          'thigh': ((0.082, 0.082, 0.17), -0.07),         # quadriceps / hamstrings, the knee slimmer
          'shin': ((0.056, 0.056, 0.115), -0.085)}        # the calf in the upper third, the ankle slim


LIMB_R = {name: r for name, r, _, _ in LIMB}


# 27/11 (the user: "anatomical limits on the whole body, as a man"): the joint ranges [deg] the twin's person is held to. Normal active
# ranges (AAOS, Greene & Heckman 1994) where the motion is generated, functional ones (Ryu 1991 wrist, Namdari 2012 shoulder, Morrey
# 1981 elbow and forearm) where a person reaching stays well inside the maximum. The legs and the pelvis come from the user's bags.
ROM = dict(trunk_rot=35.0,          # thoracolumbar axial rotation (AAOS ~45; the shoulders' and the pelvis' share kept apart)
           trunk_side=5.0,          # lateral flexion while standing and reaching (AAOS 35 max; the twin's 5 is the look of the bags)
           neck_rot=70.0, neck_flex=25.0, neck_ext=20.0,   # cervical (AAOS 80 / 50 / 60): the head's part of the gaze
           elbow_flex=(5.0, 140.0),  # elbow flexion (AAOS 0-150; Morrey 1981 functional 30-130): no hyperextension, never a fold
           hang_abd=20.0,           # the hanging arm's abduction off the hip
           mcp=90.0, pip=100.0, dip=80.0)   # finger flexion (AAOS 90 / 100 / 90)
# the comfortable azimuth of the reaching hand from the shoulders' forward [deg]: towards the reaching side (+) and across (-)
TRUNK_CONE = (-20.0, 50.0)


# 27/11: the functional ranges of the wrist and the forearm [deg]: flexion / extension and radial / ulnar deviation as Ryu et al. (J Hand
# Surg Am 1991: 54 / 60 / 17 / 40 covered all their daily tasks; ulnar kept at 30, the mean active maximum ~28), pronation / supination
# as the modern-task arc (65 / 75; Morrey 1981 and Kapandji give 50 / 50 for daily living, 71 / 81 at most)
WRIST_ROM = dict(flex=54.0, ext=60.0, radial=17.0, ulnar=30.0, pron=65.0, sup=75.0)
# 2/12 (the user's picture: stones offered on the open palm): the palm-up offer needs ~85-90 deg of supination, the normal ACTIVE range
# (AAOS 80-90, Morrey 1981 0-85), more than the 75 of modern tasks: 88 when SIM_FULL_SUPINATION=1 (the FR3 twin sets it)
if os.environ.get('SIM_FULL_SUPINATION', '0') == '1':
    WRIST_ROM['sup'] = 88.0


def wrist_angles(sh, E, wr, Rh, side):
    """27/11: the anatomical angles [deg] a hand frame Rh (x the fingers, z the palm's normal, palmar side) needs on a forearm from the
    elbow(s) E (N x 3, or 3) to the wrist wr, the upper arm from the shoulder sh: (supination, flexion, radial deviation), each signed
    (negative = pronation / extension / ulnar). The neutral forearm is the mid position (thumb up, the palm facing the body: the elbow's
    hinge axis, medial); supination turns the palm up."""
    E = np.atleast_2d(E)
    sg = 1.0 if side == 'r' else -1.0
    a = wr - E
    a = a / np.maximum(fnorm(a, axis=1, keepdims=True), 1e-9)
    h = fcross(E - sh, a)
    h = h / np.maximum(fnorm(h, axis=1, keepdims=True), 1e-9)
    n0 = -sg * h                                                    # the palm's normal at mid position (medial)
    n, x = Rh[:, 2], Rh[:, 0]
    npj = n[None, :] - (a @ n)[:, None] * a
    npj = npj / np.maximum(fnorm(npj, axis=1, keepdims=True), 1e-9)
    psi = np.arctan2(np.einsum('ij,ij->i', fcross(n0, npj), a), np.einsum('ij,ij->i', n0, npj))
    rad = sg * fcross(a, npj)                                     # the thumb's side of the turned forearm
    xa = a @ x
    flex = np.arctan2(npj @ x, xa)
    dev = np.arctan2(np.einsum('ij,j->i', rad, x), xa)
    return np.degrees(sg * psi), np.degrees(flex), np.degrees(dev)


def wrist_excess(sh, E, wr, Rh, side):
    """27/11: how far [rad, summed] the wrist and forearm would go past WRIST_ROM for each candidate elbow E."""
    sup, flex, dev = wrist_angles(sh, E, wr, Rh, side)
    r = WRIST_ROM
    ex = (np.maximum(0.0, sup - r['sup']) + np.maximum(0.0, -sup - r['pron']) + np.maximum(0.0, flex - r['flex'])
          + np.maximum(0.0, -flex - r['ext']) + np.maximum(0.0, dev - r['radial']) + np.maximum(0.0, -dev - r['ulnar']))
    return np.radians(ex)


def wrist_clamp(sh, el, wr, Rh, side):
    """27/11: the hand frame Rh brought within WRIST_ROM on the forearm el -> wr (when no elbow of the arm's swivel could hold it):
    the forearm's turn clamped, then the fingers' direction clamped in flexion and deviation; the palm's normal kept orthogonal."""
    sup, flex, dev = (float(v[0]) for v in wrist_angles(sh, el, wr, Rh, side))
    r = WRIST_ROM
    sup_c = sup
    if not (-r['pron'] <= sup <= r['sup']):   # the nearer limit around the circle: no flip of the palm between the two
        d_s, d_p = (sup - r['sup']) % 360.0, (-r['pron'] - sup) % 360.0
        sup_c = r['sup'] if d_s <= d_p else -r['pron']
    flex_c = float(np.clip(flex, -r['ext'], r['flex']))
    dev_c = float(np.clip(dev, -r['ulnar'], r['radial']))
    if (sup_c, flex_c, dev_c) == (sup, flex, dev):
        return Rh
    sg = 1.0 if side == 'r' else -1.0
    a = (wr - el) / max(float(fnorm(wr - el)), 1e-9)
    h = fcross(el - sh, a)
    h = h / max(float(fnorm(h)), 1e-9)
    n0 = -sg * h
    npj = Rotation.from_rotvec(sg * np.radians(sup_c) * a).apply(n0)   # the palm's normal of the turned forearm
    rad = sg * fcross(a, npj)
    x = a + np.tan(np.radians(flex_c)) * npj + np.tan(np.radians(dev_c)) * rad
    x /= fnorm(x)
    z = npj - (npj @ x) * x
    z /= fnorm(z)
    return np.column_stack([x, fcross(z, x), z])


def arm_cost(sh, wr, Rh, side, upper, fore):
    """2/12 (the user: "the arm is twisted; both arms can offer"): the least wrist / forearm excess [rad] over WRIST_ROM of this side's arm
    holding the hand frame Rh at the wrist wr, over 12 elbows of the arm's swivel (two-bone geometry), + the reach shortfall [m] x 10."""
    v = wr - sh
    dist = float(fnorm(v))
    a = v / max(dist, 1e-9)
    d = min(dist, (upper + fore) * 0.999)
    x = (upper ** 2 - fore ** 2 + d ** 2) / (2.0 * d)   # the elbow's projection on the shoulder-wrist line
    r = np.sqrt(max(upper ** 2 - x ** 2, 0.0))
    u1 = fcross(a, [0.0, 0.0, 1.0])
    if fnorm(u1) < 1e-6:
        u1 = np.array([1.0, 0.0, 0.0])
    u1 /= fnorm(u1)
    u2 = fcross(a, u1)
    th = np.linspace(0.0, 2 * np.pi, 12, endpoint=False)
    E = sh + x * a + r * (np.cos(th)[:, None] * u1 + np.sin(th)[:, None] * u2)
    return float(wrist_excess(sh, E, wr, Rh, side).min()) + 10.0 * max(0.0, dist - (upper + fore))


OFFER_FLEX_DEG = 40.0


def sagittal_arm(sh, fwd, up, wr_t, upper, fore, flex_max_elbow=145.0, prev_phi=None, max_step_deg=3.0, medial=None):
    """2/12 (the user: "offering, the shoulder's horizontal angle is zero; at most it rises forward"): the upper arm in the shoulder's
    sagittal plane only (no abduction): elbow = shoulder + upper (cos phi * down + sin phi * forward), phi the shoulder's flexion 0-100 deg,
    the smallest phi whose elbow is a forearm's length from the wrist target; the forearm points at it (the elbow flexed up to 145 deg).
    Returns (elbow, wrist): the wrist is the reachable point nearest the target when none is exact."""
    down = -np.asarray(up, float)
    fwd = np.asarray(fwd, float) - (np.asarray(fwd, float) @ down) * down
    fwd /= max(fnorm(fwd), 1e-9)
    phis = np.radians(np.arange(0.0, 100.5, 1.0))
    E = sh + upper * (np.cos(phis)[:, None] * down + np.sin(phis)[:, None] * fwd)
    dist = fnorm(wr_t - E, axis=1)
    ua = (E - sh) / upper
    # the elbow's flexion at each: the angle between the upper arm and the forearm pointing at the target
    fa = (wr_t - E) / np.maximum(dist[:, None], 1e-9)
    flex = np.degrees(np.arccos(np.clip(np.sum(ua * fa, axis=1), -1.0, 1.0)))
    ok = flex <= flex_max_elbow
    err = np.abs(dist - fore) + 10.0 * (~ok)
    if medial is not None:
        # 2/12, 14:50: each shoulder flexion also pays for the humerus rotation its forearm would need (outside 60 deg external / 90 deg
        # internal: 0.5 per rad of excess, a reach error of 1 cm ~ 1 deg): the arm picks a shoulder that reaches the wrist anatomically,
        # and the clamp below rarely acts (clamping alone jumped between the two limits when the forearm pointed backwards)
        a0s = np.sin(phis)[:, None] * np.asarray(up, float) + np.cos(phis)[:, None] * fwd
        md = np.asarray(medial, float) - (np.asarray(medial, float) @ fwd) * fwd - (np.asarray(medial, float) @ down) * down
        md /= max(fnorm(md), 1e-9)
        fp = fa - np.sum(fa * ua, axis=1)[:, None] * ua
        psi_all = np.arctan2(fp @ md, np.sum(fp * a0s, axis=1))
        lo_r, hi_r = -np.radians(SHOULDER_ROM['ext_rot']), np.radians(SHOULDER_ROM['int_rot'])
        wrap = lambda x: (x + np.pi) % (2 * np.pi) - np.pi
        exc = np.where((psi_all >= lo_r) & (psi_all <= hi_r), 0.0, np.minimum(np.abs(wrap(psi_all - hi_r)), np.abs(wrap(psi_all - lo_r))))
        exc = np.where(flex > 10.0, exc, 0.0)   # an arm nearly straight has no rotation to speak of
        err = err + 0.5 * exc
    good = np.flatnonzero(err < 0.002)
    # among the exact solutions (usually two), the shoulder flexion nearest the user's own when offering (bag skeletons of the
    # motion library, 4952 offering frames: median 40 deg; abduction median -4 deg, so none here; elbow flexion median 62 deg)
    i = int(good[np.argmin(np.abs(np.degrees(phis[good]) - OFFER_FLEX_DEG))]) if len(good) else int(np.argmin(err))
    if prev_phi is not None:
        # 2/12 (the user: "the arm starts well, then sometimes flips into impossible poses"): two elbows reach the same wrist (low, or
        # high with the forearm down): stay on the previous one's branch, the shoulder turning at most max_step_deg per call (30 Hz)
        lo, hi = prev_phi - max_step_deg, prev_phi + max_step_deg
        win = np.flatnonzero((np.degrees(phis) >= lo - 1e-6) & (np.degrees(phis) <= hi + 1e-6))
        i = int(win[np.argmin(err[win])])
    fa_i = fa[i]
    if medial is not None:
        # 2/12, 14:40 (the user: "shoulder and elbow still physically impossible, mostly at the start"): the forearm used to point at the
        # target whatever the direction: sideways out or back from the elbow's flexion plane, a rotation of the humerus no shoulder
        # makes. The humerus' axial rotation from the sagittal flexion plane limited to 90 deg internal (the forearm towards the belly)
        # and 60 deg external (Namdari et al. 2012, SHOULDER_ROM), the elbow's flexion to 0-flex_max_elbow: the wrist then at the
        # nearest point the arm can make
        ph_ = phis[i]
        ua = (E[i] - sh) / upper
        a0 = np.sin(ph_) * np.asarray(up, float) + np.cos(ph_) * fwd          # the neutral flexion plane's forward, normal to the humerus
        m0 = np.asarray(medial, float) - (np.asarray(medial, float) @ ua) * ua - (np.asarray(medial, float) @ a0) * a0
        if fnorm(m0) > 1e-6:
            m0 /= fnorm(m0)
            fp = fa_i - (fa_i @ ua) * ua
            th = float(np.arccos(np.clip(fa_i @ ua, -1.0, 1.0)))
            psi = float(np.arctan2(fp @ m0, fp @ a0)) if fnorm(fp) > 1e-6 else 0.0
            psi_c = float(np.clip(psi, -np.radians(SHOULDER_ROM['ext_rot']), np.radians(SHOULDER_ROM['int_rot'])))
            th_c = float(np.clip(th, 0.0, np.radians(flex_max_elbow)))
            if abs(psi_c - psi) > 1e-6 or abs(th_c - th) > 1e-6:
                fa_i = np.cos(th_c) * ua + np.sin(th_c) * (np.cos(psi_c) * a0 + np.sin(psi_c) * m0)
    wr = E[i] + fore * fa_i
    return E[i], wr, float(np.degrees(phis[i]))


# 27/11 (the user: "check the shoulder's anatomical limits too"): the shoulder's functional ranges [deg] (Namdari et al., J Shoulder Elbow
# Surg 2012, the motion of daily living: 121 flexion, 128 abduction, 46 extension, 59 external rotation, 102 internal rotation). The
# elevation capped at 120; the internal rotation at 90 (the hand on the belly; 102 is the hand behind the back); the arm behind the torso
# keeps its tighter limit from the bags (~15 deg) in pose_data
SHOULDER_ROM = dict(elev=120.0, ext_rot=60.0, int_rot=90.0)


def shoulder_angles(M, sh, E, wr):
    """27/11: the humerus in the thorax as the ISB recommends (Wu et al., J Biomech 2005: y along the humerus elbow -> shoulder, z normal
    to the plane of the humerus and the forearm): (elevation, axial rotation) [deg] for each candidate elbow E, M the torso's axes with x
    outwards on the arm's side (the left arm mirrored to the right). The axial rotation is the twist of the swing-twist split (= plane +
    axial angle of the YXY sequence: no gimbal jump with the arm hanging); positive = internal (the forearm towards the belly)."""
    E = np.atleast_2d(E)
    iso = lambda v: np.stack([v @ M[:, 1], v @ M[:, 2], v @ M[:, 0]], axis=-1)   # thorax: X forward, Y up, Z outwards
    yh = iso(sh - E)
    yh = yh / np.maximum(fnorm(yh, axis=1, keepdims=True), 1e-9)
    fa = iso(wr - E)
    zh = fcross(fa, yh)
    zh = zh / np.maximum(fnorm(zh, axis=1, keepdims=True), 1e-9)
    xh = fcross(yh, zh)
    q = Rotation.from_matrix(np.stack([xh, yh, zh], axis=-1)).as_quat()          # x y z w
    elev = np.degrees(np.arccos(np.clip(yh[:, 1], -1.0, 1.0)))
    tw = 2.0 * np.arctan2(q[:, 1], q[:, 3])
    tw = (tw + np.pi) % (2 * np.pi) - np.pi
    return elev, np.degrees(tw)


def shoulder_excess(M, sh, E, wr):
    """27/11: how far [rad, summed] each candidate elbow takes the shoulder past SHOULDER_ROM."""
    elev, rot = shoulder_angles(M, sh, E, wr)
    r = SHOULDER_ROM
    return np.radians(np.maximum(0.0, elev - r['elev']) + np.maximum(0.0, rot - r['int_rot']) + np.maximum(0.0, -rot - r['ext_rot']))


def phalanx_len(n):
    f, k = n[2:-2], int(n[-1])
    return (THUMB if f == 'thumb' else FINGERS[f][1])[k] * HL


def _qwxyz(R):
    return Rotation.from_matrix(R).as_quat()[[3, 0, 1, 2]]


def _q_z_to(v):
    """Quaternion (w x y z) turning +z onto v."""
    v = v / max(fnorm(v), 1e-9)
    c = float(v[2])
    if c < -0.999999:
        return np.array([0.0, 1.0, 0.0, 0.0])
    q = np.r_[1.0 + c, fcross([0.0, 0.0, 1.0], v)]
    return q / fnorm(q)


SKIN_NPZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'skin', 'mh_skin.npz')
USE_SKIN = os.environ.get('SIM_SKIN', '1') != '0' and os.path.exists(SKIN_NPZ)
GARMENT_RGBA = {'sweater': SWEATER, 'trousers': TROUSERS, 'shoes': '.12 .12 .13 1', 'skin': SKIN, 'hair': HAIR}


def skin_xml():
    """26/11: the <deformable> section of the MakeHuman skin (mh_skin.py): one skin per garment, each bone the twin body it follows."""
    if not USE_SKIN:
        return ''
    z = np.load(SKIN_NPZ, allow_pickle=True)
    V, T, G = z['verts'], z['tris'], z['tri_garment']
    out = '<deformable>'
    for gname in sorted(set(G)):
        tris = T[G == gname]
        used = np.unique(tris.ravel())
        loc = -np.ones(len(V), int)
        loc[used] = np.arange(len(used))
        bones = ''
        for body in z['bodies']:
            ids, w = z[f'v_{body}'], z[f'w_{body}']
            keep = loc[ids] >= 0
            if not keep.any():
                continue
            bname = f'pb_{body}'
            bones += (f'<bone body="{bname}" bindpos="{" ".join(f"{x:.5f}" for x in z[f"bp_{body}"])}" '
                      f'bindquat="{" ".join(f"{x:.6f}" for x in z[f"bq_{body}"])}" '
                      f'vertid="{" ".join(map(str, loc[ids[keep]]))}" vertweight="{" ".join(f"{x:.4f}" for x in w[keep])}"/>')
        out += (f'<skin name="person_{gname}" rgba="{GARMENT_RGBA[gname]}" inflate="0.001" '
                f'vertex="{" ".join(f"{x:.5f}" for x in V[used].ravel())}" face="{" ".join(map(str, loc[tris].ravel()))}">{bones}</skin>')
    return out + '</deformable>'


def skin_hand_bodies():
    """26/11: the bodies the skin's hands follow: each side's palm and 15 phalanges (no geoms; twin_body.skin_hands poses them)."""
    return [f'h{sd}' for sd in 'lr'] + [f'f{sd}_{f}_{k}' for sd in 'lr' for f in list(FINGERS) + ['thumb'] for k in range(3)]


def eye_geoms(group):
    """26/11: the eyeballs at MakeHuman's eye joints (its eyes are a separate mesh), in the head body's frame (the skin's binding)."""
    if not USE_SKIN:
        return ''
    z = np.load(SKIN_NPZ, allow_pickle=True)
    hp = z['bp_head']
    out = ''
    for e in (z['eye_l'], z['eye_r']):
        p = np.asarray(e, float) - hp
        out += (f'<geom type="sphere" size="0.0118" pos="{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}" rgba=".95 .95 .93 1.0" group="{group}"/>'
                f'<geom type="sphere" size="0.0055" pos="{p[0]:.4f} {p[1] + 0.0095:.4f} {p[2]:.4f}" rgba=".28 .18 .10 1.0" group="{group}"/>'
                f'<geom type="sphere" size="0.0027" pos="{p[0]:.4f} {p[1] + 0.0122:.4f} {p[2]:.4f}" rgba=".03 .03 .03 1.0" group="{group}"/>')
    return out


def ghost(xml_str):
    """26/11: with the skin the person's capsules and ellipsoids stay (the object's collision, the fingers' rays, the D405's rays: mj_ray
    skips only alpha 0) but are not seen: alpha 0.001 (drawn in the transparent pass, which writes no depth)."""
    # 26/11: hidden by their groups now (cell_sim HAND_G/BODY_G, not drawn: no shadows); SIM_SKIN_GHOST=<alpha> draws them see-through
    alpha = os.environ.get('SIM_SKIN_GHOST')
    return re.sub(r'rgba="([^"]*) 1"', rf'rgba="\1 {alpha}"', xml_str) if (USE_SKIN and alpha) else xml_str


def finger_names():
    return [f'f_{f}_{k}' for f in list(FINGERS) + ['thumb'] for k in range(3)]


def xml(hand_group=2, body_group=4):
    """The mocap bodies of the person (no 'hand' body: the twin keeps its own, where the object is attached)."""
    g = lambda s: f'group="{s}"'
    out = ''
    for name, r, col, length in LIMB:   # the forearms and the hanging hand in the hand's group: the grasp's rays see them (as the old sleeve)
        grp = hand_group if name.startswith(('forearm', 'hang_hand')) else body_group
        if name == 'hang_hand':   # 26/11: a flat hand, the palm and the closed fingers, the thumb along it
            out += (f'<body name="pb_{name}" mocap="true"><geom type="ellipsoid" size="0.042 0.017 0.055" pos="0 0 -0.02" rgba="{col}" {g(grp)}/>'
                    f'<geom type="ellipsoid" size="0.038 0.014 0.045" pos="0 0.002 0.045" rgba="{col}" {g(grp)}/>'
                    f'<geom type="capsule" fromto="0.035 0.008 -0.04 0.045 0.012 0.01" size="0.011" rgba="{col}" {g(grp)}/></body>')
            continue
        mus = MUSCLE.get(name[:-2])
        extra = (f'<geom type="ellipsoid" size="{mus[0][0]} {mus[0][1]} {mus[0][2]}" pos="0 0 {mus[1]}" rgba="{col}" {g(grp)}/>'
                 if mus else '')
        out += f'<body name="pb_{name}" mocap="true"><geom type="capsule" size="{r} {length / 2:.4f}" rgba="{col}" {g(grp)}/>{extra}</body>'
    w, h = L['shoulder'], L['torso']
    # 26/11: the torso in three parts as an adult man's (chest ~33 x 25 cm, waist ~31 x 23, hips ~35 x 24: typical adult male proportions,
    # e.g. the ANSUR II survey; the user's shoulders 31.5 cm between the acromion keypoints): the pelvis in the trousers, the abdomen, the
    # chest, the shoulder girdle with the clavicles, the trapezius sloping from the neck to each shoulder; the back flatter than the front
    gb = g(body_group)
    out += (f'<body name="pb_body" mocap="true">'
            f'<geom type="ellipsoid" size="0.175 0.12 0.11" pos="0 -0.005 0.06" rgba="{TROUSERS}" {gb}/>'          # pelvis / hips
            f'<geom type="ellipsoid" size="0.150 0.115 0.13" pos="0 0.005 0.22" rgba="{SWEATER}" {gb}/>'          # abdomen
            f'<geom type="ellipsoid" size="0.165 0.125 0.15" pos="0 0.012 0.38" rgba="{SWEATER}" {gb}/>'          # chest
            f'<geom type="capsule" fromto="0.145 0 0.50 -0.145 0 0.50" size="0.065" rgba="{SWEATER}" {gb}/>'      # shoulder girdle
            f'<geom type="capsule" fromto="0.03 -0.01 0.57 0.15 0 0.52" size="0.045" rgba="{SWEATER}" {gb}/>'     # trapezius
            f'<geom type="capsule" fromto="-0.03 -0.01 0.57 -0.15 0 0.52" size="0.045" rgba="{SWEATER}" {gb}/>'
            f'<geom type="capsule" fromto="0.02 0.07 0.53 0.13 0.04 0.52" size="0.022" rgba="{SWEATER}" {gb}/>'    # clavicles under the sweater
            f'<geom type="capsule" fromto="-0.02 0.07 0.53 -0.13 0.04 0.52" size="0.022" rgba="{SWEATER}" {gb}/>'
            f'</body>'
            # 26/11: the face (the user: "the face more human"): the cranium, the jaw and chin, the cheekbones, eyes with their whites,
            # irises and lids, eyebrows, the nose's bridge and tip, the lips, the ears, the hair on the top and the back
            f'<body name="pb_head" mocap="true">{eye_geoms(4)}'
            f'<geom type="ellipsoid" size="0.076 0.092 0.105" pos="0 0 0.01" rgba="{SKIN}" {gb}/>'                 # cranium
            f'<geom type="ellipsoid" size="0.060 0.065 0.052" pos="0 0.020 -0.055" rgba="{SKIN}" {gb}/>'            # jaw
            f'<geom type="ellipsoid" size="0.032 0.03 0.028" pos="0 0.07 -0.088" rgba="{SKIN}" {gb}/>'             # chin
            f'<geom type="ellipsoid" size="0.017 0.010 0.012" pos="0.040 0.066 -0.010" rgba="{SKIN}" {gb}/>'       # cheekbones
            f'<geom type="ellipsoid" size="0.017 0.010 0.012" pos="-0.040 0.066 -0.010" rgba="{SKIN}" {gb}/>'
            f'<geom type="sphere" size="0.0125" pos="0.031 0.072 0.018" rgba=".95 .95 .93 1" {gb}/>'                # eye whites
            f'<geom type="sphere" size="0.0125" pos="-0.031 0.072 0.018" rgba=".95 .95 .93 1" {gb}/>'
            f'<geom type="sphere" size="0.0058" pos="0.031 0.0805 0.018" rgba=".28 .18 .10 1" {gb}/>'                # irises
            f'<geom type="sphere" size="0.0058" pos="-0.031 0.0805 0.018" rgba=".28 .18 .10 1" {gb}/>'
            f'<geom type="sphere" size="0.0028" pos="0.031 0.0848 0.018" rgba=".03 .03 .03 1" {gb}/>'               # pupils
            f'<geom type="sphere" size="0.0028" pos="-0.031 0.0848 0.018" rgba=".03 .03 .03 1" {gb}/>'
            f'<geom type="ellipsoid" size="0.016 0.008 0.004" pos="0.031 0.076 0.029" rgba="{SKIN}" {gb}/>'        # upper lids
            f'<geom type="ellipsoid" size="0.016 0.008 0.004" pos="-0.031 0.076 0.029" rgba="{SKIN}" {gb}/>'
            f'<geom type="ellipsoid" size="0.019 0.006 0.0035" pos="0.032 0.079 0.041" euler="0 0.12 0" rgba="{HAIR}" {gb}/>'   # eyebrows
            f'<geom type="ellipsoid" size="0.019 0.006 0.0035" pos="-0.032 0.079 0.041" euler="0 -0.12 0" rgba="{HAIR}" {gb}/>'
            f'<geom type="ellipsoid" size="0.0075 0.012 0.022" pos="0 0.087 0.002" euler="0.35 0 0" rgba="{SKIN}" {gb}/>'        # nose bridge
            f'<geom type="ellipsoid" size="0.0105 0.0095 0.0085" pos="0 0.094 -0.016" rgba="{SKIN}" {gb}/>'           # nose tip
            f'<geom type="ellipsoid" size="0.016 0.005 0.0032" pos="0 0.084 -0.040" rgba=".72 .42 .38 1" {gb}/>'   # upper lip
            f'<geom type="ellipsoid" size="0.015 0.005 0.0036" pos="0 0.082 -0.047" rgba=".70 .40 .36 1" {gb}/>'   # lower lip
            f'<geom type="ellipsoid" size="0.008 0.016 0.025" pos="0.075 0 0.004" rgba="{SKIN}" {gb}/>'                # ears
            f'<geom type="ellipsoid" size="0.008 0.016 0.025" pos="-0.075 0 0.004" rgba="{SKIN}" {gb}/>'
            f'<geom type="ellipsoid" size="0.079 0.094 0.058" pos="0 -0.014 0.066" rgba="{HAIR}" {gb}/>'           # hair: top
            f'<geom type="ellipsoid" size="0.078 0.05 0.08" pos="0 -0.05 0.01" rgba="{HAIR}" {gb}/>'               # hair: back
            f'</body>')
    for sd in ('l', 'r'):
        out += (f'<body name="pb_foot_{sd}" mocap="true"><geom type="ellipsoid" size="0.05 0.13 0.045" rgba=".12 .12 .13 1" {g(body_group)}/></body>'
                f'<body name="pb_delt_{sd}" mocap="true"><geom type="sphere" size="0.058" rgba="{SWEATER}" {g(body_group)}/></body>'
                f'<body name="pb_elbow_{sd}" mocap="true"><geom type="sphere" size="0.042" rgba="{SWEATER}" {g(body_group)}/></body>'
                f'<body name="pb_knee_{sd}" mocap="true"><geom type="sphere" size="0.062" rgba="{TROUSERS}" {g(body_group)}/></body>'
                f'<body name="pb_wrist_{sd}" mocap="true"><geom type="sphere" size="0.03" rgba="{SKIN}" {g(hand_group)}/></body>')
    for n in finger_names():   # the phalanges of the reaching hand (hand group: the D405 sees them)
        k = int(n[-1])
        out += f'<body name="pb_{n}" mocap="true"><geom type="capsule" size="{RAD[k]} {phalanx_len(n) / 2:.4f}" rgba="{SKIN}" {g(hand_group)}/></body>'
    if USE_SKIN:
        out += ''.join(f'<body name="pb_{n}" mocap="true"/>' for n in skin_hand_bodies() + ['chest'])
    return ghost(out)


def hand_geoms(group=2):
    """The palm of the twin's 'hand' body (x towards the fingers, z the palm's normal; origin at the palm centre 2.5 cm behind the
    knuckles, as the old box): a plate with the thenar pad, the wrist."""
    return ghost(f'<geom type="box" size="0.043 0.045 0.013" pos="-0.022 0 0" rgba="{SKIN}" group="{group}"/>'
            f'<geom type="capsule" fromto="-0.05 0.03 -0.002 -0.01 0.042 -0.002" size="0.016" rgba="{SKIN}" group="{group}"/>'
            f'<geom type="capsule" fromto="-0.075 -0.025 0 -0.075 0.025 0" size="0.022" rgba="{SKIN}" group="{group}"/>')


class TwinBody:
    """Poses the bodies of xml() from the scripted person, writes them into the mocap arrays."""

    def __init__(self, m):
        import mujoco
        bid = lambda n: m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)]
        self.m = m
        self.ids = {n[3:]: bid(n) for n in [f'pb_{x}' for x, _, _, _ in LIMB] + ['pb_body', 'pb_head']
                    + [f'pb_{p}_{sd}' for p in ('foot', 'delt', 'elbow', 'knee', 'wrist') for sd in 'lr'] + [f'pb_{f}' for f in finger_names()]
                    + ([f'pb_{n}' for n in skin_hand_bodies() + ['chest']] if USE_SKIN else [])}
        self.hand_id = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'hand')]
        if USE_SKIN:   # the hanging hand's bind and each skin hand body's, for the hand that does not offer
            from scipy.spatial.transform import Rotation
            z = np.load(SKIN_NPZ, allow_pickle=True)
            T = lambda k: (np.asarray(z[f'bp_{k}'], float), Rotation.from_quat(np.asarray(z[f'bq_{k}'], float)[[1, 2, 3, 0]]).as_matrix())
            self.skin_rel = {}
            self.arm_bind = {k: T(k)[1] for k in ('forearm_l', 'forearm_r', 'hl', 'hr', 'hang_l', 'hang_r')}
            # 27/11 (the user: "the object goes through the fingers: they must be physical"): the phalanx capsules (8-10 mm, on the
            # bone's axis) were thinner than the skin's fingers (10-13 mm) and these sit 4-8 mm towards the palm side, where the object
            # rests: an object could sink ~8 mm into the visible finger unseen. Each phalanx's collision capsule fitted to its skin: the
            # vertices it owns (weight > 0.6) in its bind frame -> the axis offset and the radius (97th percentile)
            self.fskin = {}
            # and the palm's skin (the knuckles' pads a thin handle rests on), in the hand body's frame: its surface's height per point
            self.palm_skin = {}
            for sd in 'lr':
                if f'v_h{sd}' in z.files:
                    w_ = np.asarray(z[f'w_h{sd}'], float)
                    p_, R_ = T(f'h{sd}')
                    self.palm_skin[sd] = (np.asarray(z['verts'], float)[np.asarray(z[f'v_h{sd}'])[w_ > 0.6]] - p_) @ R_
            for n in skin_hand_bodies():
                if n.startswith(('fl_', 'fr_')) and f'v_{n}' in z.files:
                    w_ = np.asarray(z[f'w_{n}'], float)
                    if (w_ > 0.6).sum() < 20:
                        continue
                    p_, R_ = T(n)
                    Lc = (np.asarray(z['verts'], float)[np.asarray(z[f'v_{n}'])[w_ > 0.6]] - p_) @ R_
                    c_ = Lc[:, :2].mean(0)
                    self.fskin[n] = (c_, float(np.percentile(fnorm(Lc[:, :2] - c_, axis=1), 97)))
            self.sh_half = float(z['sh_half']) if 'sh_half' in z.files else None
            self.neck_geo = (np.asarray(z['neck_rel'], float), np.asarray(z['neck_dir'], float), float(z['neck_len'])) \
                if 'neck_rel' in z.files else None
            if 'bp_chest' in z.files:   # the chest rigid on the pelvis body (the scripted pose, no recorded shoulders)
                pb_, Rb_ = T('body')
                pc_, Rc_ = T('chest')
                self.chest_rel = (Rb_.T @ (pc_ - pb_), Rb_.T @ Rc_)
            for sd in 'lr':
                ph, Rhg = T(f'hang_{sd}')
                for n in skin_hand_bodies():
                    if n[1] == sd:
                        p, R = T(n)
                        self.skin_rel[n] = (Rhg.T @ (p - ph), Rhg.T @ R)
        self.shift = np.zeros(2)   # the step taken towards a palm out of reach (smoothed)
        # 2/12 (FR3 twin, the user: "he stands inside the table"): the standing point never past this y (the table's edge minus the body's
        # depth); None = no limit (the KUKA cell)
        self.stand_max_y = None
        self.max_lean_deg = 15.0   # 2/12: the FR3 twin keeps the upper body off the table (only the arm and the hand go over it)
        self.fsegs = {}            # 26/11: the phalanges as capsules (penetration)
        # 26/11 (the user: "the body looks the same: use the person's movements in the bags"): the whole body from the user's own recorded
        # motion (motion_library.MotionMatcher), the reaching arm corrected by IK; SIM_BODY=ik the scripted pose of before
        self.mm = None
        import os
        if os.environ.get('SIM_BODY', 'data') != 'ik':
            try:
                from motion_library import MotionMatcher
                self.mm = MotionMatcher()
            except Exception as e:  # noqa: BLE001  no library built: the scripted pose
                print(f'twin_body: no motion library ({e!r}): scripted pose', flush=True)
        self.prev_palm, self.prev_t = None, None
        self.shoulders, self.side = None, None

    def _seg(self, d, name, a, b, ref=None):
        """A bone (fixed length in the model) from a towards b; the limbs kept as capsules for the object's collision check (segs).
        ref: the bone's x (its twist) instead of the torso's right."""
        if name.startswith('f_'):
            a_, b_, r_ = np.asarray(a, float).copy(), np.asarray(b, float).copy(), RAD[int(name[-1])]
            fs = getattr(self, 'fskin', {}).get(f"f{getattr(self, 'side_now', 'l')}_{name[2:]}")
            if fs is not None and getattr(self, 'seg_ref', None) is not None:   # 27/11: the capsule of the skin's finger
                from mh_skin import frame
                Rf = frame(b_ - a_, self.seg_ref)
                off = Rf[:, 0] * fs[0][0] + Rf[:, 1] * fs[0][1]
                a_, b_, r_ = a_ + off, b_ + off, max(r_, fs[1])
            self.fsegs[name] = (a_, b_, r_)
        r = LIMB_R.get(name)
        if r is not None:
            self.segs.append((np.asarray(a, float).copy(), np.asarray(b, float).copy(), r + 0.005))
            if not hasattr(self, 'seg_named'):
                self.seg_named = {}
            self.seg_named[name] = (np.asarray(a, float).copy(), np.asarray(b, float).copy(), r + 0.005)   # 2/12: self-collision
        d.mocap_pos[self.ids[name]] = (a + b) / 2
        # 26/11: with the skin, the bone's twist is fixed by a reference (the torso's right for the limbs, the hand's y for the fingers),
        # as mh_skin.py binds it; the minimal rotation from z flipped the twist of a hanging arm (the skin twisted)
        ref = getattr(self, 'seg_ref', None) if ref is None else ref
        if ref is not None:
            from mh_skin import frame
            d.mocap_quat[self.ids[name]] = _qwxyz(frame(b - a, ref))
        else:
            d.mocap_quat[self.ids[name]] = _q_z_to(b - a)

    def _arm(self, d, sd, sh, el, wr, Rhand=None, hkey=None):
        """27/11 (the user: "the elbow bends backwards"): the arm's skin twisted from the ELBOW'S HINGE, not from the torso's right. The
        bind (mh_skin.py) gives the upper arm and the forearm the torso's right as x, which for MakeHuman's arms is their flexion axis:
        so x = the hinge (upper x forearm) keeps the biceps and the elbow's crease on the inside of the bend whatever the humerus' rotation
        (the torso's right put the crease on the wrong side with the elbow out or back). Near the straight arm (no hinge) the previous
        frame's. The forearm also takes 45 % of the hand's twist relative to it (pronation / supination: the radius turns, a forearm
        twist bone as in game rigs), so the wrist's skin does not wring (candy wrapper)."""
        from mh_skin import frame
        ua, fa = el - sh, wr - el
        h = fcross(ua, fa)
        s_ = float(fnorm(h)) / max(float(fnorm(ua) * fnorm(fa)), 1e-9)
        ar = getattr(self, 'arm_ref', None)
        if ar is None:
            ar = self.arm_ref = {}
        prev = ar.get(sd, self.seg_ref)
        w = float(np.clip(s_ / 0.25, 0.0, 1.0))
        ref = w * h / max(float(fnorm(h)), 1e-12) + (1.0 - w) * (prev - (prev @ ua) * ua / max(float(ua @ ua), 1e-12))
        if fnorm(ref) < 0.2:
            ref = h if s_ > 1e-3 else prev
        ref = ref / max(float(fnorm(ref)), 1e-12)
        ar[sd] = ref
        self._seg(d, f'upper_arm_{sd}', sh, el, ref)
        rf = ref
        if Rhand is not None and getattr(self, 'arm_bind', None):
            from scipy.spatial.transform import Rotation
            Rf = frame(fa, ref)
            D = (Rf.T @ Rhand) @ (self.arm_bind[f'forearm_{sd}'].T @ self.arm_bind[hkey]).T
            q = Rotation.from_matrix(D).as_quat()            # x y z w, the twist about the forearm's z
            th = 2.0 * np.arctan2(q[2], q[3])
            th = (th + np.pi) % (2 * np.pi) - np.pi
            tw = getattr(self, 'tw_s', {})
            th = tw.get(sd, th) + 0.5 * (((th - tw.get(sd, th)) + np.pi) % (2 * np.pi) - np.pi)   # no flip at +-180
            tw[sd] = th
            self.tw_s = tw
            th = float(np.clip(th, -2.6, 2.6)) * 0.45
            rf = Rf @ np.array([np.cos(th), np.sin(th), 0.0])
        self._seg(d, f'forearm_{sd}', el, wr, rf)

    def _put(self, d, name, p, R=None):
        d.mocap_pos[self.ids[name]] = p
        if R is not None:
            d.mocap_quat[self.ids[name]] = _qwxyz(R)

    def pose(self, d, torso_xy, facing, palm, Rh, hand='open', visible=True, hold_h=None):
        """torso_xy: the person's standing point; facing: horizontal unit forward; palm, Rh: the twin's hand frame (x fingers, z normal);
        hand: 'open' | 'hold' | 'fist'. visible False: the person off the scene (a replay without a person). hold_h: the height of the
        object's top over the palm (26/11, the object lying on the palm): the fingers rise along its far face to ~80 % of it, so they
        close around it without covering its top (where the gripper's pad pushes)."""
        self.segs = []   # 26/11: the capsules of this pose (cell_sim.clear_of_body: no object inside the person)
        self.Rh_used = None   # 27/11: set by pose_data (the hand within the wrist's ranges)
        if visible and self.mm is not None:
            return self.pose_data(d, torso_xy, facing, palm, Rh, hand)
        if not visible:
            for i in self.ids.values():
                d.mocap_pos[i] = [0.0, 0.0, -50.0]
            return
        up = np.array([0.0, 0.0, 1.0])
        f = np.r_[facing[:2], 0.0]
        f /= max(fnorm(f), 1e-9)
        left = fcross(up, f)
        wrist_t = palm + Rh @ np.array([-0.075, 0.0, 0.0])              # the wrist behind the palm (hand_geoms)
        base = np.r_[torso_xy + self.shift, FLOOR]
        hip_c = base + np.array([0.0, 0.0, L['thigh'] + L['shin'] + 0.07])
        lat = float((wrist_t - hip_c) @ left)   # the arm on the palm's side reaches (hysteresis: no swap for a hand near the middle)
        if getattr(self, 'force_side', None) in ('l', 'r'):   # 2/12: the hand chosen for the whole offer (the world)
            self.side = self.force_side
        elif getattr(self, 'both_arms', False):
            # 2/12: the arm whose wrist holds this hand's orientation within its ranges (a right hand's frame on the left arm wrung the
            # forearm), the nearer side as a tie-break; a swap only for a clear gain (0.35 rad), never within 0.5 s of the last
            sh_of = lambda sg_: hip_c + up * L['torso'] * 0.96 + sg_ * left * L['shoulder']
            cost = {sd_: arm_cost(sh_of(1.0 if sd_ == 'l' else -1.0), wrist_t, Rh, sd_, L['upper'], L['fore'])
                    + 0.3 * max(0.0, (-lat if sd_ == 'l' else lat)) for sd_ in 'lr'}
            best = min(cost, key=cost.get)
            import time as _tm
            now_ = _tm.time()
            if self.side is None or (best != self.side and cost[self.side] - cost[best] > 0.35
                                     and now_ - getattr(self, 'side_t', 0.0) > 0.5):
                self.side, self.side_t = best, now_
        elif self.side is None or (self.side == 'l' and lat < -0.08) or (self.side == 'r' and lat > 0.08):
            self.side = 'l' if lat >= 0.0 else 'r'
        side = self.side
        sgn = 1.0 if side == 'l' else -1.0
        reach = L['upper'] + L['fore']
        # lean the upper body towards the wrist so the shoulder comes within 99 % of the arm, at most 15 deg (a person steps closer
        # rather than bending far); then step
        lean_ax, tilt = np.zeros(3), 0.0
        for _ in range(2):
            def shoulder_at(tilt_):
                R_ = Rotation.from_rotvec(lean_ax * tilt_).as_matrix() if tilt_ else np.eye(3)
                return hip_c + R_ @ (up * L['torso'] * 0.96 + sgn * left * L['shoulder']), R_
            sh, R_lean = shoulder_at(0.0)
            dvec = wrist_t - sh
            # 26/11: the lean only FORWARD (about the left axis), never sideways (a hand low at the side tilted the whole body sideways)
            lean_ax = left.copy() if float(dvec @ f) > 0.0 else np.zeros(3)   # about +left the chest tips towards f
            tilt = 0.0
            for a in np.linspace(0.0, np.radians(self.max_lean_deg), 8):
                sh, R_lean = shoulder_at(a)
                tilt = a
                if fnorm(wrist_t - sh) <= 0.99 * reach:
                    break
            excess = fnorm(wrist_t - sh) - 0.99 * reach
            if excess > 0.0 and getattr(self, 'no_step', False):   # 2/12: the FR3 twin's person does not walk (the hand is kept within reach)
                break
            if excess > 0.0:   # still too far: the body steps that much towards it (kept, smoothed: no jump)
                hd = np.r_[(wrist_t - sh)[:2], 0.0]
                stepv = 0.5 * excess * hd[:2] / max(fnorm(hd), 1e-9)
                if getattr(self, 'step_max', None):   # 2/12: a slow, smooth step (the user: "no jerks")
                    nv_ = float(fnorm(stepv))
                    stepv = stepv * min(1.0, self.step_max / max(nv_, 1e-9))
                self.shift = self.shift + stepv
                if self.stand_max_y is not None and torso_xy[1] + self.shift[1] > self.stand_max_y:
                    self.shift[1] = self.stand_max_y - torso_xy[1]   # at the table's edge: it leans, it does not walk into it
                base = np.r_[torso_xy + self.shift, FLOOR]
                hip_c = base + np.array([0.0, 0.0, L['thigh'] + L['shin'] + 0.07])
            else:
                self.shift = 0.97 * self.shift   # back to the standing point when the hand comes back
                break
        R_body = R_lean @ np.column_stack([-left, f, up])     # the torso ellipsoids: x across (right), y forward, z up
        self._put(d, 'body', hip_c - up * 0.02, R_body)
        if USE_SKIN and getattr(self, 'chest_rel', None) is not None:
            self._put(d, 'chest', hip_c - up * 0.02 + R_body @ self.chest_rel[0], R_body @ self.chest_rel[1])
        self.seg_ref = R_body[:, 0]
        sh_c = hip_c + R_lean @ (up * L['torso'] * 0.96)
        self.segs.append((hip_c + up * 0.10, sh_c - R_lean @ (up * 0.05), 0.15))   # the torso (its ellipsoids, as a capsule)
        shoulders = {s_: sh_c + R_lean @ (sg * left * L['shoulder']) for s_, sg in (('l', 1.0), ('r', -1.0))}
        self.shoulders = (shoulders['l'], shoulders['r'], sh_c + R_lean @ (up * 0.25) + 0.10 * f)
        neck_top = sh_c + R_lean @ (up * L['neck'])
        self._seg(d, 'neck', sh_c, neck_top)
        self._put(d, 'head', neck_top + R_lean @ (up * 0.10), R_lean @ np.column_stack([-left, f, up]))
        # the reaching arm: two-bone IK, the elbow towards down + outwards
        sh = shoulders[side]
        dv = wrist_t - sh
        a, b = L['upper'], L['fore']
        # 2/12 (the user: "anatomical limits on every joint"): the elbow flexes 0-145 deg only (AAOS; never backwards): the wrist at least
        # the distance of a 145 deg flexion from the shoulder, at most the straight arm
        d_min = float(np.sqrt(a * a + b * b - 2 * a * b * np.cos(np.radians(180.0 - 145.0))))
        dist = float(np.clip(fnorm(dv), d_min, reach * 0.999))
        u = dv / max(fnorm(dv), 1e-9)
        wr = sh + u * dist
        cos_a = (a * a + dist * dist - b * b) / (2 * a * dist)
        ang = np.arccos(np.clip(cos_a, -1.0, 1.0))
        pole0 = -up + 0.6 * sgn * left
        pole0 = pole0 - (pole0 @ u) * u
        pole0 /= max(fnorm(pole0), 1e-9)
        el = sh + a * (np.cos(ang) * u + np.sin(ang) * pole0)
        if getattr(self, 'limits', False):
            # 2/12: the elbow's swivel (16 around the shoulder-wrist axis) that keeps the wrist and the shoulder within their ranges
            # (WRIST_ROM, SHOULDER_ROM), the elbow out of the torso, and closest to the natural down-and-out elbow
            w2 = fcross(u, pole0)
            th = np.linspace(-np.pi, np.pi, 16, endpoint=False)
            P = np.cos(th)[:, None] * pole0 + np.sin(th)[:, None] * w2
            E = sh + a * (np.cos(ang) * u + np.sin(ang) * P)
            Mb = R_lean @ np.column_stack([sgn * left, f, up])   # x outwards on the arm's side (shoulder_angles)
            # 2/12 (the user: "offering, the upper arm stays against the body, at most a little forward"): the upper arm's elevation off the
            # torso penalised (0.6 per rad), so the elbow stays at the side and the forearm does the reaching
            elev = np.radians(shoulder_angles(Mb, sh, E, wr)[0])
            cost = (wrist_excess(sh, E, wr, Rh, side) + shoulder_excess(Mb, sh, E, wr) + 0.15 * (1.0 - np.cos(th))
                    + 0.6 * elev)
            tc0, tc1 = hip_c + up * 0.10, sh_c - R_lean @ (up * 0.05)   # the torso as a capsule, r 0.15
            tt = np.clip((E - tc0) @ (tc1 - tc0) / max((tc1 - tc0) @ (tc1 - tc0), 1e-9), 0.0, 1.0)
            din = fnorm(E - tc0 - tt[:, None] * (tc1 - tc0), axis=1)
            cost = cost + 5.0 * np.maximum(0.0, 0.15 + 0.045 - din)
            el = E[int(np.argmin(cost))]
            if getattr(self, 'sagittal', False):   # 2/12: no abduction: the elbow in the shoulder's sagittal plane (sagittal_arm)
                ph = getattr(self, 'sag_phi', {})
                el, wr, ph[side] = sagittal_arm(sh, R_lean @ f, R_lean @ up, wrist_t, a, b, prev_phi=ph.get(side),
                                                medial=-sgn * (R_lean @ left))
                self.sag_phi = ph
            # the hand turned into the wrist's and forearm's ranges (WRIST_ROM): wrist_clamp repeated until within 1 deg (one pass is
            # approximate: the clamps of the turn, the flexion and the deviation interact)
            Rc = Rh
            for _ in range(6):
                Rc = wrist_clamp(sh, el, wr, Rc, side)
                if float(wrist_excess(sh, el[None], wr, Rc, side).min()) < np.radians(1.0):
                    break
            self.Rh_used = Rc
            Rh = Rc   # the skin hand and the fingers drawn as the wrist can hold them
        self._seg(d, f'upper_arm_{side}', sh, el)
        self._seg(d, f'forearm_{side}', el, wr)
        self._put(d, f'delt_{side}', sh)
        self._put(d, f'elbow_{side}', el)
        self._put(d, f'wrist_{side}', wr)
        # the other arm hangs, a little forward
        o = 'r' if side == 'l' else 'l'
        so = shoulders[o]
        eo = so - up * L['upper'] + 0.04 * f
        wo = eo - up * L['fore'] * 0.97 + 0.07 * f
        self._seg(d, f'upper_arm_{o}', so, eo)
        self._seg(d, f'forearm_{o}', eo, wo)
        self._seg(d, 'hang_hand', wo, wo - up * 0.13 + 0.01 * f)
        self._put(d, f'delt_{o}', so)
        self._put(d, f'elbow_{o}', eo)
        self._put(d, f'wrist_{o}', wo)
        # legs, straight, feet along the facing
        for s_, sg in (('l', 1.0), ('r', -1.0)):
            hp = hip_c + sg * left * L['hip']
            kn = hp - up * L['thigh']
            an = kn - up * L['shin']
            self._seg(d, f'thigh_{s_}', hp, kn)
            self._seg(d, f'shin_{s_}', kn, an)
            self._put(d, f'knee_{s_}', kn)
            self._put(d, f'foot_{s_}', np.r_[an[:2] + 0.05 * f[:2], FLOOR + 0.045], np.column_stack([-left, f, up]))
        self.hand_state, self.side_now = hand, side
        if not getattr(self, 'fingers_later', False):
            self.fingers(d, None, palm, Rh, hand)

    def gaze(self, R_head, hp, palm, v, f, now):
        """26/11 (the user: "the head looking at the hand"): the head turned towards where the hand will be 0.3 s later (the gaze leads
        the hand: Johansson, Westling, Backstrom & Flanagan, J. Neurosci. 2001, eye-hand coordination; Land & Hayhoe, Vision Res. 2001),
        or towards the gripper once it is within 30 cm of the hand (the handover's contact point). The recorded head's own motion kept for
        30 %; the yaw within +-70 deg of the body, the pitch -40 .. +25 deg (anatomical, as skeleton_fit.py), filtered (time constant
        0.15 s: the head follows the eyes, smoothly)."""
        tgt = palm + 0.3 * v
        g = getattr(self, 'gripper', None)
        if g is not None and fnorm(np.asarray(g) - palm) < 0.30:
            tgt = np.asarray(g, float)
        dv = tgt - hp
        if fnorm(dv) < 1e-6:
            return R_head
        yaw_b = np.arctan2(f[1], f[0])
        yaw = np.arctan2(dv[1], dv[0])
        dyaw = np.clip((yaw - yaw_b + np.pi) % (2 * np.pi) - np.pi, np.radians(-70), np.radians(70))
        # 26/11 (the user: "the head bent down"): the eyes do part of a downward look, the head ~60 % of it (at most 25 deg down)
        pitch = np.clip(0.6 * np.arctan2(dv[2], fnorm(dv[:2])), np.radians(-25), np.radians(20))
        yaw = yaw_b + dyaw
        fwd = np.array([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), np.sin(pitch)])
        fwd = 0.7 * fwd + 0.3 * R_head[:, 1]
        dt = now - getattr(self, 'gaze_t', now - 1.0)
        prev = getattr(self, 'gaze_f', fwd)
        k = 1.0 - np.exp(-max(dt, 0.0) / 0.15)
        fwd = prev + k * (fwd - prev)
        fwd /= max(fnorm(fwd), 1e-9)
        self.gaze_f, self.gaze_t = fwd, now
        right = fcross(fwd, [0.0, 0.0, 1.0])
        right /= max(fnorm(right), 1e-9)
        up = fcross(right, fwd)
        return np.column_stack([right, fwd, up])   # the head's x right, y the face's forward, z up (its geoms: the face on +y)

    def pose_data(self, d, torso_xy, facing, palm, Rh, hand):
        """26/11: the body from the motion library: the frame whose reaching palm (and its motion) best matches the scripted one, in the
        person's frame (pelvis on the floor, forward = facing); the reaching arm then put on the scripted wrist by two-bone IK, the elbow
        swivel taken from the recorded elbow."""
        import time as _t
        now = _t.time()
        up = np.array([0.0, 0.0, 1.0])
        f = np.r_[facing[:2], 0.0]
        f /= max(fnorm(f), 1e-9)
        left = fcross(up, f)
        R = np.column_stack([left, f, up])
        org = np.r_[torso_xy + self.shift, FLOOR]
        loc = lambda p: R.T @ (np.asarray(p, float) - org)
        wrist_t = palm + Rh @ np.array([-0.075, 0.0, 0.0])
        lat = float((wrist_t - org) @ left)
        if self.side is None or (self.side == 'l' and lat < -0.08) or (self.side == 'r' and lat > 0.08):
            self.side = 'l' if lat >= 0.0 else 'r'
        side = self.side
        v = np.zeros(3) if self.prev_palm is None or now - self.prev_t > 0.5 else (palm - self.prev_palm) / max(now - self.prev_t, 1e-3)
        self.prev_palm, self.prev_t = palm.copy(), now
        frz = bool(getattr(self, 'freeze', False))
        rm = getattr(self, 'rematch_s', None)   # 2/12: still, but a new library pose every rematch_s (crossfaded by body_tau)
        if rm is not None and frz and now - getattr(self, 'rematch_t', 0.0) >= rm:
            self.rematch_t, frz = now, False
        Lf, tR, hR = self.mm.query(now, side, loc(palm), R.T @ v, loc(palm + 0.3 * v), freeze=frz)
        # 26/11 (the user: "jerky, a lot"): the library is 15 fps and its crossfades bend: the joints (in the person's frame) through a
        # critically damped filter (two first-order stages, 0.06 s each), so the body moves without steps at 30 Hz
        dt_f = float(np.clip(now - getattr(self, 'lf_t', now), 0.0, 0.1))
        self.lf_t = now
        if getattr(self, 'lf_s', None) is None or self.lf_s[0].shape != Lf.shape or dt_f <= 0.0:
            self.lf_s = [Lf.copy(), Lf.copy()]
        else:
            al = 1.0 - np.exp(-dt_f / getattr(self, 'body_tau', 0.06))   # 2/12: the FR3 twin uses a slower body (0.35 s)
            self.lf_s[0] = self.lf_s[0] + al * (Lf - self.lf_s[0])
            self.lf_s[1] = self.lf_s[1] + al * (self.lf_s[0] - self.lf_s[1])
        Lf = self.lf_s[1]
        W = org + Lf @ R.T                                      # the library frame's joints in the world
        from motion_library import J as MJ
        # 26/11 (the user: "the elbow and the shoulder move unnaturally"): the recorded shoulders are 31-34 cm apart (171304 / 162429),
        # the skin's shoulder joints 38 cm: the arm bones started inside the skin's shoulders (a pinched, moving deltoid) and the width
        # jumped when the library changed recording. The shoulders put at the skin's width about their recorded middle, each arm moved
        # with its shoulder
        if USE_SKIN and getattr(self, 'sh_half', None):
            W = W.copy()
            c = (W[MJ['sh_l']] + W[MJ['sh_r']]) / 2
            xs = W[MJ['sh_r']] - W[MJ['sh_l']]
            xs /= max(fnorm(xs), 1e-9)
            for s_, sg_ in (('l', -1.0), ('r', 1.0)):
                dsh = c + sg_ * self.sh_half * xs - W[MJ[f'sh_{s_}']]
                for j_ in ('sh', 'el', 'wr', 'pa'):
                    W[MJ[f'{j_}_{s_}']] += dsh
        # 27/11 (the user: "then it bends the whole body, not nice"): the recorded torso leans sideways up to 19 deg (p99) when the user
        # reached low and out; the upper body (shoulders, arms, neck, head) rolled back about the lumbar spine to at most 5 deg sideways
        pel0 = (W[MJ['hip_l']] + W[MJ['hip_r']]) / 2
        tv = W[MJ['neck0']] - pel0
        roll = float(np.arctan2(tv @ left, tv @ up))
        lim = np.radians(ROM['trunk_side'])
        if abs(roll) > lim:
            from scipy.spatial.transform import Rotation as _Rot
            Rr = _Rot.from_rotvec(np.sign(roll) * (abs(roll) - lim) * f).as_matrix()
            piv = pel0 + 0.10 * up
            W = W.copy()
            for n_ in ('sh', 'el', 'wr', 'pa'):
                for s_ in 'lr':
                    W[MJ[f'{n_}_{s_}']] = piv + Rr @ (W[MJ[f'{n_}_{s_}']] - piv)
            for n_ in ('neck0', 'neck1', 'head0', 'head1'):
                W[MJ[n_]] = piv + Rr @ (W[MJ[n_]] - piv)
        # 27/11 (the user: "the shoulder cannot bend like that"; "anatomical limits on the whole body"): with the person turned (40 deg is
        # the usual stance) the hand ended up beside or behind the reaching shoulder, the arm stretched across. A person turns the
        # trunk towards the hand: the upper body yawed about the spine (the pelvis stays) until the hand is within the reaching
        # side's comfortable cone (TRUNK_CONE), the twist at most ROM['trunk_rot'] (thoracolumbar rotation, AAOS ~45 deg), low-passed
        # (0.3 s) so it never jumps
        sg_side = 1.0 if side == 'r' else -1.0
        c_sh = (W[MJ['sh_l']] + W[MJ['sh_r']]) / 2
        xs = W[MJ['sh_r']] - W[MJ['sh_l']]
        ft = fcross(up, xs)
        ft = np.r_[ft[:2], 0.0] / max(fnorm(ft[:2]), 1e-9)
        hd = np.r_[(wrist_t - c_sh)[:2], 0.0]
        az = float(np.arctan2(fcross(ft, hd) @ up, ft @ hd)) * -sg_side   # > 0: towards the reaching side
        lo, hi = np.radians(TRUNK_CONE[0]), np.radians(TRUNK_CONE[1])
        want = (az - hi) if az > hi else (az - lo) if az < lo else 0.0
        want = float(np.clip(want, -np.radians(ROM['trunk_rot']), np.radians(ROM['trunk_rot'])))
        ys = getattr(self, 'yaw_s', 0.0)
        ys = ys + (1.0 - np.exp(-dt_f / 0.3)) * (want - ys) if dt_f > 0.0 else ys
        self.yaw_s = ys
        Ryaw = np.eye(3)
        if abs(ys) > 1e-4:
            from scipy.spatial.transform import Rotation as _Rot
            Ryaw = _Rot.from_rotvec(-sg_side * ys * up).as_matrix()
            piv = (W[MJ['hip_l']] + W[MJ['hip_r']]) / 2
            W = W.copy()
            for n_ in ('sh', 'el', 'wr', 'pa'):
                for s_ in 'lr':
                    W[MJ[f'{n_}_{s_}']] = piv + Ryaw @ (W[MJ[f'{n_}_{s_}']] - piv)
            for n_ in ('neck0', 'neck1', 'head0', 'head1'):
                W[MJ[n_]] = piv + Ryaw @ (W[MJ[n_]] - piv)
        self.trunk_yaw = float(np.degrees(ys))
        g = lambda n: W[MJ[n]]
        # the reaching arm: two-bone IK from the recorded shoulder to the scripted wrist, the elbow towards the recorded one
        sh, el_rec = g(f'sh_{side}'), g(f'el_{side}')
        reach = L['upper'] + L['fore']
        dv = wrist_t - sh
        # 26/11: a person steps before the arm locks straight. 27/11 (the user: "it jerks forward sometimes, it must be natural"): the
        # goal used to be pushed further every frame while the body was still moving (a spring chasing a moving goal: jerks). Now one
        # step at a time: when the hand is past 85 % of the arm, a step that brings it to 75 %, on a minimum-jerk profile (Flash & Hogan
        # 1985) of 0.45-0.8 s; back to the standing point only once the hand is well inside (60 %). Also in the gesture: a step moves the
        # body without turning it, so the person's axes (the shoulders) stay as they are
        excess = float(fnorm(dv)) - 0.85 * reach
        st = getattr(self, 'step', None)
        if st is not None and now - st[2] >= st[3]:
            self.shift, st = st[1].copy(), None
        if st is None and not getattr(self, 'no_step', False):   # 2/12: the FR3 twin's person stands still at the table (no steps)
            to = None
            if excess > 0.0:
                hd = np.r_[dv[:2], 0.0]
                to = self.shift + (float(fnorm(dv)) - 0.75 * reach) * hd[:2] / max(fnorm(hd), 1e-9)
                if getattr(self, 'stand_max_y', None) is not None:   # 2/12: never a step into the table
                    to = to.copy()
                    to[1] = min(to[1], self.stand_max_y - torso_xy[1])
            elif float(fnorm(dv)) < 0.60 * reach and fnorm(self.shift) > 0.03 and not frz:
                to = np.zeros(2)
            if to is not None and fnorm(to - self.shift) > 0.02:
                st = (self.shift.copy(), to, now, float(np.clip(fnorm(to - self.shift) / 0.5, 0.45, 0.8)))
        if st is not None:
            tau = float(np.clip((now - st[2]) / st[3], 0.0, 1.0))
            self.shift = st[0] + (st[1] - st[0]) * (10 * tau ** 3 - 15 * tau ** 4 + 6 * tau ** 5)
        self.step = st
        a, b = L['upper'], L['fore']
        # 27/11: the elbow within its range (ROM['elbow_flex']): never locked straight or hyperextended, never folded flat
        e0, e1 = np.radians(180.0 - ROM['elbow_flex'][0]), np.radians(180.0 - ROM['elbow_flex'][1])   # the inner angle at the elbow
        d_max, d_min = np.sqrt(a * a + b * b - 2 * a * b * np.cos(e0)), np.sqrt(a * a + b * b - 2 * a * b * np.cos(e1))
        dist = float(np.clip(fnorm(dv), d_min, d_max))
        u = dv / max(fnorm(dv), 1e-9)
        ang = np.arccos(np.clip((a * a + dist * dist - b * b) / (2 * a * dist), -1.0, 1.0))
        # 27/11 (the user: "the elbow bends backwards, unnatural; follow my body's landmarks in the bags"): the elbow went behind the
        # back with the hand at the hip: "down" made perpendicular to a shoulder-wrist line pointing down-forward is BACKWARDS, and the
        # recorded elbow belonged to a frame whose wrist was elsewhere. Now the swivel the user holds for THIS wrist (MotionMatcher.swivel:
        # the recorded elbows of the bags around the same wrist, both arms), then the nearest swivel that respects what the bags show
        # (the upper arm never more than ~15 deg behind the torso: fwd >= -0.26), the elbow out of the torso and not raised over the
        # shoulder with the hand low (Kim, Rosen et al. 2012: the swivel; Tolani et al. 2000: the swivel within joint limits)
        Rt_ = Ryaw @ R @ tR
        sg = 1.0 if side == 'r' else -1.0
        M = Rt_ * np.array([sg, 1.0, 1.0])               # the torso's axes with x outwards on this side
        outw = M[:, 0]
        # 27/11 (the user: "the arm bends the wrong way when it starts forward"): "down" made perpendicular to a hand low and out turned
        # INWARDS (the elbow towards the body, the arm bent backwards). A human elbow points back when the forearm goes forward (the
        # flexion is forward): back, down and a little out
        pdef = -0.6 * M[:, 1] - 0.6 * M[:, 2] + 0.4 * outw
        pdef = pdef / fnorm(pdef)
        mix = float(os.environ.get('SIM_SWIVEL_DATA', '0.3'))
        e_t = (mix * (M @ self.mm.swivel(M.T @ dv / reach)) + (1.0 - mix) * pdef) if self.mm is not None else pdef
        p0 = e_t - (e_t @ u) * u
        if fnorm(p0) < 1e-3:
            p0 = pdef - (pdef @ u) * u
        p0 /= max(fnorm(p0), 1e-9)
        q0 = fcross(u, p0)
        phis = np.radians(np.arange(-180.0, 180.0, 5.0))
        dirs = np.cos(phis)[:, None] * p0 + np.sin(phis)[:, None] * q0
        E = sh + a * (np.cos(ang) * u + np.sin(ang) * dirs)
        Ul = (E - sh) @ M / a                               # the upper arm in the torso (out, fwd, up)
        Er = (E - (g('sh_l') + g('sh_r')) / 2) @ M          # the elbow from the shoulders' middle
        pen = (np.maximum(0.0, -0.26 - Ul[:, 1]) + np.maximum(0.0, Ul[:, 2] - 0.5)
               + np.maximum(0.0, 0.17 - Er[:, 0]) * (Er[:, 1] < 0.10))
        # 27/11 (the user: "the hand is completely unnatural, put anatomical constraints, look at the literature"): the hand's frame is
        # scripted (palm up, fingers away from the torso) and nothing tied it to the forearm. Each candidate elbow now also pays for the
        # wrist it would need to hold that hand: forearm pronation / supination and wrist flexion / extension / deviation beyond the
        # functional ranges (wrist: Ryu et al., J Hand Surg 1991; forearm: Morrey 1981, Kapandji, the 65 / 75 deg of modern tasks)
        wex = wrist_excess(sh, E, sh + u * dist, Rh, side) + shoulder_excess(M, sh, E, sh + u * dist)
        k_ = int(np.argmin((1.0 - np.cos(phis)) + 100.0 * pen + (0.0 if os.environ.get('SIM_WRIST_ROM') == '0' else 3.0) * wex))
        pole = dirs[k_]
        # the elbow's direction low-passed (0.15 s): no jump between frames
        ps = getattr(self, 'pole_s', None)
        if ps is not None and ps[0] == side and dt_f > 0.0:
            pole = ps[1] + (1.0 - np.exp(-dt_f / 0.15)) * (pole - ps[1])
        self.pole_s = (side, pole.copy())
        pole = pole - (pole @ u) * u
        if fnorm(pole) < 1e-4:
            pole = p0
        pole /= max(fnorm(pole), 1e-9)
        el = sh + a * (np.cos(ang) * u + np.sin(ang) * pole)
        # near the straight arm the IK elbow swings with the pole: its direction from the shoulder low-passed (0.06 s), the upper arm's
        # length kept (the forearm to the wrist differs by a few mm at most)
        es = getattr(self, 'el_s', None)
        if es is not None and es[0] == side and dt_f > 0.0:
            ed = es[1] + (1.0 - np.exp(-dt_f / 0.06)) * ((el - sh) - es[1])
            el = sh + a * ed / max(fnorm(ed), 1e-9)
        self.el_s = (side, el - sh)
        wr = sh + u * dist
        # 27/11: no elbow could hold the scripted hand within the wrist's ranges (the swivel above): the hand turned within them, the palm
        # kept where it is, the arm solved again on the new wrist with the same elbow direction
        for _ in range(4 if os.environ.get('SIM_WRIST_ROM') != '0' else 0):   # the new elbow turns the forearm's hinge: again
            Rc = wrist_clamp(sh, el, wr, Rh, side)
            if Rc is Rh:
                break
            Rh = Rc
            dv = palm + Rh @ np.array([-0.075, 0.0, 0.0]) - sh
            dist = float(np.clip(fnorm(dv), d_min, d_max))
            u = dv / max(fnorm(dv), 1e-9)
            ang = np.arccos(np.clip((a * a + dist * dist - b * b) / (2 * a * dist), -1.0, 1.0))
            pl = (el - sh) - ((el - sh) @ u) * u
            pl = pl / fnorm(pl) if fnorm(pl) > 1e-6 else pole
            el = sh + a * (np.cos(ang) * u + np.sin(ang) * pl)
            wr = sh + u * dist
        if os.environ.get('SIM_WRIST_ROM') != '0':   # still out after the arm's passes: the hand turned on the wrist as it is (the palm
            Rh = wrist_clamp(sh, el, wr, Rh, side)    # moves by a few mm), so the ranges always hold
        self.Rh_used = Rh
        if os.environ.get('SIM_WRIST_STATS'):   # 27/11: every generated joint of this frame, for the per-joint range check
            sup_, flex_, dev_ = (float(v[0]) for v in wrist_angles(sh, el, wr, Rh, side))
            elev_, rot_ = (float(v[0]) for v in shoulder_angles(M, sh, el, wr))
            ua_, fa_ = el - sh, wr - el
            elb_ = float(np.degrees(np.arccos(np.clip(ua_ @ fa_ / max(fnorm(ua_) * fnorm(fa_), 1e-9), -1, 1))))
            js = getattr(self, 'jstats', None)
            if js is None:
                js = self.jstats = {'rows': [], 't': now}
            js['rows'].append([sup_, flex_, dev_, elev_, rot_, elb_, getattr(self, 'trunk_yaw', 0.0)] + list(M.T @ ua_) + list(M.T @ fa_)
                              + list(M[:, 0]) + [1.0 if side == 'r' else -1.0])
            if now - js['t'] > 20.0:
                js['t'] = now
                A = np.array(js['rows'])
                r, w_ = ROM, WRIST_ROM
                chk = [('forearm sup/pron', A[:, 0], -w_['pron'], w_['sup']), ('wrist flex/ext', A[:, 1], -w_['ext'], w_['flex']),
                       ('wrist rad/uln', A[:, 2], -w_['ulnar'], w_['radial']), ('shoulder elevation', A[:, 3], 0.0, SHOULDER_ROM['elev']),
                       ('shoulder int/ext rot', A[:, 4], -SHOULDER_ROM['ext_rot'], SHOULDER_ROM['int_rot']),
                       ('elbow flexion', A[:, 5], r['elbow_flex'][0] - 0.5, r['elbow_flex'][1] + 0.5),
                       ('trunk rotation', A[:, 6], -r['trunk_rot'] - 0.5, r['trunk_rot'] + 0.5)]
                print('JOINTS n %d: ' % len(A) + '; '.join(f'{nm} out {100 * np.mean((v < lo_ - 1) | (v > hi_ + 1)):.1f} % '
                      f'(p1/p99 {np.percentile(v, 1):.0f}/{np.percentile(v, 99):.0f}, range {lo_:.0f}..{hi_:.0f})' for nm, v, lo_, hi_ in chk), flush=True)
                bad = np.abs(A[:, 4]) > 120
                if bad.any():
                    print(f'JOINTS bad rot {100 * bad.mean():.0f} %: upper arm (out, fwd, up) {np.round(100 * np.median(A[bad][:, 7:10], 0)).tolist()} '
                          f'forearm {np.round(100 * np.median(A[bad][:, 10:13], 0)).tolist()} M_x(world) {np.round(np.median(A[bad][:, 13:16], 0), 2).tolist()} side {A[bad][0, 16]:+.0f}', flush=True)
        self.segs = []
        pel = (g('hip_l') + g('hip_r')) / 2
        Rb_ = R @ tR
        rb = float(np.arctan2(Rb_[:, 2] @ left, Rb_[:, 2] @ up))   # 27/11: the pelvis' own sideways lean limited too (5 deg)
        if abs(rb) > np.radians(5.0):
            from scipy.spatial.transform import Rotation as _Rot
            Rb_ = _Rot.from_rotvec(np.sign(rb) * (abs(rb) - np.radians(5.0)) * f).as_matrix() @ Rb_
        self._put(d, 'body', pel - up * 0.02, Rb_)
        if USE_SKIN:   # 26/11: the chest follows the recorded shoulders and neck (mh_skin.chest_frame)
            from mh_skin import chest_frame
            self._put(d, 'chest', (g('sh_l') + g('sh_r')) / 2, chest_frame(g('sh_l'), g('sh_r'), g('neck0') - pel))
        self.seg_ref = (Ryaw @ R @ tR)[:, 0]   # the torso's right: the limbs' twist (the skin's binding)
        self.segs.append((pel + up * 0.10, g('neck0') - up * 0.05, 0.15))
        n0, n1 = g('neck0'), g('neck1')
        if USE_SKIN and getattr(self, 'neck_geo', None) is not None:   # 26/11: the neck from the chest, MakeHuman's proportions
            from mh_skin import chest_frame
            Rc = chest_frame(g('sh_l'), g('sh_r'), g('neck0') - pel)
            nrel, ndir, nlen = self.neck_geo
            n0 = (g('sh_l') + g('sh_r')) / 2 + Rc @ nrel
            n1 = n0 + nlen * (Rc @ ndir)
        self._seg(d, 'neck', n0, n1)
        Rg = self.gaze(R @ hR, n1 + R @ np.array([0.0, 0.02, 0.045]), palm, v, f, now)
        hp = n1 + Rg @ np.array([0.0, 0.02, 0.045])   # the head's centre over the top of the neck, turned with the head
        self._put(d, 'head', hp, Rg)
        self.shoulders = (g('sh_l'), g('sh_r'), g('head0') + 0.6 * (g('head1') - g('head0')) + 0.10 * (R @ hR)[:, 1])
        self._arm(d, side, sh, el, wr, Rh, f'h{side}')
        self._put(d, f'delt_{side}', sh)
        self._put(d, f'elbow_{side}', el)
        self._put(d, f'wrist_{side}', wr)
        o = 'r' if side == 'l' else 'l'
        # 26/11 (the user: "the hand still goes through his body"): the man's hips (the skin) are wider than the recording's outline:
        # the hanging arm is abducted about the shoulder (around the torso's forward axis) until the wrist is 22 cm out of the midline
        so, eo, wo, po = g(f'sh_{o}'), g(f'el_{o}'), g(f'wr_{o}'), g(f'pa_{o}')
        Rt = Ryaw @ R @ tR
        out = Rt[:, 0] * (1.0 if o == 'r' else -1.0)                 # outwards on that side
        need = 0.22 - float((wo - pel) @ out)
        if need > 0.0:
            ax = Rt[:, 1]
            th = min(need / max(fnorm(wo - so), 0.1), np.radians(ROM['hang_abd']))   # 27/11: at most 20 deg (an arm out like a wing otherwise)
            from scipy.spatial.transform import Rotation as _Rot
            for sg_ in (1.0, -1.0):
                Rr = _Rot.from_rotvec(sg_ * th * ax).as_matrix()
                if float((so + Rr @ (wo - so) - pel) @ out) > float((wo - pel) @ out):
                    break
            eo, wo, po = (so + Rr @ (x - so) for x in (eo, wo, po))
        hdir = po - wo
        from mh_skin import frame as _fr
        self._arm(d, o, so, eo, wo, _fr(hdir, self.seg_ref), f'hang_{o}')
        self._seg(d, 'hang_hand', wo, wo + 0.13 * hdir / max(fnorm(hdir), 1e-9))
        self._put(d, f'delt_{o}', so)
        self._put(d, f'elbow_{o}', eo)
        self._put(d, f'wrist_{o}', wo)
        for s_ in 'lr':
            self._seg(d, f'thigh_{s_}', g(f'hip_{s_}'), g(f'kn_{s_}'))
            self._seg(d, f'shin_{s_}', g(f'kn_{s_}'), g(f'an_{s_}'))
            self._put(d, f'knee_{s_}', g(f'kn_{s_}'))
            fa, fb = g(f'an_{s_}'), g(f'to_{s_}')
            yv = np.r_[(fb - fa)[:2], 0.0]
            yv = yv / fnorm(yv) if fnorm(yv) > 1e-6 else f
            self._put(d, f'foot_{s_}', np.r_[((fa + fb) / 2)[:2], FLOOR + 0.045], np.column_stack([fcross(yv, up), yv, up]))
        self.hand_state, self.side_now = hand, side
        if not getattr(self, 'fingers_later', False):
            self.fingers(d, None, palm, Rh, hand)

    def _frad(self, side, fname, k):
        """27/11: a phalanx's radius for closing it on the object: its skin's radius plus its axis' offset (the skin's surface, whichever
        side faces the object), at least the capsule's."""
        fs = getattr(self, 'fskin', {}).get(f'f{side}_{fname}_{k}')
        return RAD[k] if fs is None else max(RAD[k], fs[1] + float(fnorm(fs[0])))

    def penetration(self, V):
        """26/11: the deepest a phalanx goes into the object (> 0 = inside by that much) [m], 9 points along each phalanx (KD-tree)."""
        tree = getattr(self, 'tree', None)
        if tree is None:
            from scipy.spatial import cKDTree
            tree = cKDTree(V)
        worst = -1.0
        ps, pp = getattr(self, 'palm_skin', {}).get(getattr(self, 'side_now', 'l')), getattr(self, 'palm_pose', None)
        if ps is not None and pp is not None:   # 27/11: an object vertex under the palm skin's surface (same x, y in the hand frame)
            from scipy.spatial import cKDTree
            O = (np.asarray(V, float) - pp[0]) @ pp[1]
            O = O[(O[:, 2] < ps[:, 2].max() + 0.005) & (O[:, 2] > ps[:, 2].max() - 0.03)]
            if len(O):
                tp = getattr(self, '_palm_tree', None)
                if tp is None or tp[0] is not ps:
                    tp = self._palm_tree = (ps, cKDTree(ps[:, :2]))
                for j, nn in enumerate(tp[1].query_ball_point(O[:, :2], 0.004)):
                    if nn:
                        worst = max(worst, float(ps[nn, 2].max() - O[j, 2]))
        for a, b, r in self.fsegs.values():
            q = a + np.linspace(0.0, 1.0, 9)[:, None] * (b - a)
            dd = tree.query(q, distance_upper_bound=r + 0.01)[0]
            if np.isfinite(dd).any():
                worst = max(worst, r - float(dd[np.isfinite(dd)].min()))
        return worst

    def fingers(self, d, m, palm, Rh, hand, obj_group=1):
        """The reaching hand's fingers, in the hand frame (knuckles 2 cm ahead of the palm centre, curling towards +z). 26/11 (the user: "the
        banana goes through my sleeve: physics, nothing may go through the hand"): with the model m given (and the object already placed,
        mj_kinematics done), each joint curls only until its phalanx would touch the object: a ray along the phalanx (MuJoCo mj_ray on the
        object's geom group, the real mesh) shorter than the phalanx plus its radius stops it. 'hold' curls up to the fist's angles and so
        closes AROUND the object, resting on its surface; 'open' and 'fist' as before, but never inside it."""
        side = getattr(self, 'side_now', 'l')
        self.palm_pose = (np.asarray(palm, float).copy(), np.asarray(Rh, float).copy())
        given = getattr(self, 'given_chain', None)   # 23/12: the grip solved on the skin (natural.py): (joints per finger, the thumb's bend axis), hand frame
        if given is not None and hand == 'hold':
            import natural
            self.seg_ref = Rh[:, 1]
            self.chain_pts = {}
            for fname, c in given[0].items():
                pts = [palm + Rh @ np.asarray(q, float) for q in c]
                self.chain_pts[fname] = [np.array(q, float) for q in pts]
                for k in range(3):
                    ref = None if fname != 'thumb' else Rh @ natural.thumb_ref_side(np.asarray(c[k], float), np.asarray(c[k + 1], float), np.asarray(given[1], float), side)
                    self._seg(d, f'f_{fname}_{k}', pts[k], pts[k + 1], ref)
            self.skin_hands(d, side, palm, Rh)
            return
        self.seg_ref = Rh[:, 1]   # 26/11: the fingers' twist (the skin's binding)
        c_max = CURL['fist'] if hand in ('hold', 'fist') else CURL.get(hand, CURL['open'])
        # 26/11 (the user: "held tight in the fist the robot never finds a grasp: the object raised between the thumb and the other four
        # fingers"): 'pinch' (the default grip of an offered object) curls only as far as the finger pads under and beside the object, never
        # over its top; 'glass' (mugs, cans: "around it like a glass, the handle free") wraps the fingers around its body
        if hand == 'hold' and getattr(self, 'grip', 'side') == 'pinch':
            c_max = (0.9, 0.8, 0.5)
        if hand == 'hold' and getattr(self, 'grip', 'side') == 'support':   # the fingers under the object: a slight curl, stopped by it
            c_max = (0.35, 0.40, 0.30)
        # 'side' (26/11, the default): the fist's angles, each joint stopped on the object's surface; a finger that meets nothing (below a
        # low object) closes into the palm, never under the object
        X, Z = Rh[:, 0], Rh[:, 2]
        grp = np.zeros(6, np.uint8)
        grp[obj_group] = 1
        gid = np.zeros(1, np.int32)
        import mujoco

        V = getattr(self, 'obj_world_verts', None)
        tree = None
        if m is not None and V is not None and len(V):
            from scipy.spatial import cKDTree
            near = np.sum((V - palm) ** 2, axis=1) < 0.25 ** 2   # only the part of the object a finger can reach
            tree = cKDTree(V[near]) if near.any() else None
        self.tree = tree
        # 10/12/2026 (the twin at 0.65-0.80 x real time; cProfile 9/12: fingers() 9 ms a call, half of place_person): the curl angles
        # depend only on the object's pose in the hand frame (and the grip): kept while that pose moves less than 2 mm, the phalanges
        # then placed with them (no rays / KD-tree queries)
        ckey = None
        if m is not None and V is not None and len(V):
            idx = [0, len(V) // 3, (2 * len(V)) // 3, len(V) - 1]
            rel = np.round((np.asarray(V)[idx] - palm) @ Rh / 0.002).astype(int)
            tt_ = getattr(self, 'thumb_target', None)
            ttr = tuple(np.round((np.asarray(tt_, float) - palm) @ Rh / 0.002).astype(int)) if tt_ is not None else None
            fc_ = getattr(self, 'finger_curls', None)
            # 10/12 (the user: "decide the grip at the start: the fingers stay still and are only carried by the arm"): the key is
            # the grip itself (object, mode, hand), not the object's pose in the hand: the fingers are solved once per offer
            ckey = (hand, getattr(self, 'grip', None), side, len(V),
                    tuple(sorted((k_, tuple(v_)) for k_, v_ in fc_.items())) if fc_ else None)
        cache = getattr(self, '_finger_cache', None)
        hit = cache is not None and ckey is not None and cache[0] == ckey
        angles = cache[1] if hit else {}
        cur = {'name': None}

        def free(p, dirv, L, r):
            if m is None:
                return True
            # 26/11 (the user: "the hands still go through the objects"): the phalanx as a CAPSULE against the object's mesh vertices (5
            # points along it, its radius + 2 mm; a KD-tree), not only a ray along its axis (a phalanx grazing the object passed)
            if tree is not None:
                q = np.asarray(p, float) + np.linspace(0.0, 1.0, 5)[:, None] * (L * np.asarray(dirv, float))
                if np.isfinite(tree.query(q, distance_upper_bound=r + 0.002)[0]).any():
                    return False
            dist = mujoco.mj_ray(m, d, np.asarray(p, float), np.asarray(dirv, float), grp, 1, -1, gid)
            return dist < 0 or dist > L + r

        def chain(p, base, bend, lens, radii, start=(0.0, 0.0, 0.0)):
            """Three phalanges from p, each turning by up to its c_max from the previous one, stopped by the object."""
            pts, angle = [p], 0.0
            got = []
            for k in range(3):
                best = start[k]
                if hit and cur['name'] in angles:
                    best = angles[cur['name']][k]
                elif m is not None and hand in ('hold', 'fist'):
                    best = None
                    for a in np.linspace(0.0, start[k], 12):   # curl while the phalanx stays off the object (start: this finger's max)
                        dv = np.cos(angle + a) * base + np.sin(angle + a) * bend
                        if not free(p, dv, lens[k], radii[k]):
                            break
                        best = a
                    if best is None:   # 26/11: already touching it straight: open the joint backwards until the phalanx is free
                        best = -0.9
                        for a in np.linspace(-0.1, -0.9, 9):
                            dv = np.cos(angle + a) * base + np.sin(angle + a) * bend
                            if free(p, dv, lens[k], radii[k]):
                                best = a
                                break
                elif m is None and hand == 'hold' and getattr(self, 'hold_c', None) is not None:
                    best = self.hold_c[k]
                got.append(best)
                angle += best
                dv = np.cos(angle) * base + np.sin(angle) * bend
                q = p + dv * lens[k]
                pts.append(q)
                p = q
            if ckey is not None and not hit:
                angles[cur['name']] = got
            return pts

        for fname, (y, ratios) in FINGERS.items():
            p0 = palm + Rh @ np.array([0.02, y * (1.0 if side == 'l' else -1.0), 0.0])
            cm = CURL['open'] if hand == 'point' and fname == 'index' else c_max
            fc = getattr(self, 'finger_curls', None)   # 2/12: the offer's pose (grips.POSES): each finger its own curl, still stopped by the object
            if hand == 'hold' and fc and fname in fc:
                cm = fc[fname]
            cur['name'] = fname
            pts = chain(p0, X, Z, [r * HL for r in ratios], [self._frad(side, fname, k) for k in range(3)], cm)
            self.chain_pts = getattr(self, 'chain_pts', {})
            self.chain_pts[fname] = [np.array(q, float) for q in pts]   # 2/12: MCP, PIP, DIP, tip (the tracker's landmarks)
            for k in range(3):
                self._seg(d, f'f_{fname}_{k}', pts[k], pts[k + 1])
        # the thumb: from the thenar side, along the palm turned 40 deg out, curling over the palm with the others
        ts = 1.0 if side == 'l' else -1.0
        Y = Rh[:, 1] * ts
        p0 = palm + Rh @ np.array([-0.035, 0.045 * ts, -0.003])
        # 26/11 (the user: "the opposable thumb is in a rather unnatural position"): the whole thumb used to point straight at the
        # target, so its metacarpal stood up out of the palm like a peg. A thumb's metacarpal stays near the palm's plane (radial
        # abduction ~20-60 deg, palmar abduction at most ~40 deg at the CMC joint) and the two phalanges do the opposing: the metacarpal
        # now within those limits (towards the target when holding; 40 deg radial, 20 deg palmar at rest), the phalanges from its head
        # aimed at the target (at most 60 deg off the metacarpal) and curling until they touch the object
        tt = getattr(self, 'thumb_target', None)
        hold_t = hand == 'hold' and tt is not None
        az, el = np.radians(40.0), np.radians(20.0)
        if hold_t:
            vt = np.asarray(tt, float) - p0
            az = float(np.clip(np.arctan2(vt @ Y, vt @ X), np.radians(15.0), np.radians(70.0)))   # 10/12: 20-60 -> 15-70 (CMC: the metacarpal does the aiming)
            el = float(np.clip(np.arctan2(vt @ Z, np.hypot(vt @ X, vt @ Y)), np.radians(0.0), np.radians(50.0)))
            if getattr(self, 'thumb_inplane', False):
                # 10/12/2026 (the user: "to be natural the thumb goes on in the same direction as the palm / back of the hand"): in a fist
                # (power: the cup's handle, the hammer) the thumb lies along the hand's plane, out of it at most THUMB_INPLANE_DEG
                el = min(el, np.radians(THUMB_INPLANE_DEG))
        d0 = np.cos(el) * (np.cos(az) * X + np.sin(az) * Y) + np.sin(el) * Z
        lt = [r * HL for r in THUMB]
        p1 = p0 + lt[0] * d0
        d1 = d0
        if hold_t:
            d1 = np.asarray(tt, float) - p1
            d1 /= max(fnorm(d1), 1e-9)
            cang = float(np.clip(d1 @ d0, -1.0, 1.0))
            # 10/12/2026 (the user: "a fold where the first phalanx starts, a man is not made like that"): the thumb's MCP flexes
            # 0-50 deg and barely deviates sideways (Barakat 2013; Hume 1990): the proximal phalanx at most THUMB_MCP_DEG off the
            # metacarpal (was 60, a visible kink at the knuckle); the metacarpal itself turned towards the target instead (below)
            lim = np.radians(THUMB_MCP_DEG)
            if np.arccos(cang) > lim:
                pp = d1 - cang * d0
                pp /= max(fnorm(pp), 1e-9)
                d1 = np.cos(lim) * d0 + np.sin(lim) * pp
        if hold_t and getattr(self, 'thumb_inplane', False):   # 10/12: the phalanges go on along the hand's plane as well
            zc = float(d1 @ Z)
            lim_z = np.sin(np.radians(THUMB_INPLANE_DEG))
            if zc > lim_z:
                d1 = d1 - (zc - lim_z) * Z
                d1 /= max(fnorm(d1), 1e-9)
        bend = 0.6 * Z - 0.4 * Y
        bend = bend - (bend @ d1) * d1
        bend /= fnorm(bend)
        th_max = (0.25, 0.35, 0.3) if (hand == 'hold' and getattr(self, 'grip', '') == 'support') else tuple(0.6 * a for a in c_max)
        c_keep = c_max
        c_max = (th_max[1], th_max[2], 0.0)
        cur['name'] = 'thumb'
        ph = chain(p1, d1, bend, [lt[1], lt[2], 0.002], [self._frad(side, 'thumb', 1), self._frad(side, 'thumb', 2),
                                                         self._frad(side, 'thumb', 2)], (th_max[1], th_max[2], 0.0))
        c_max = c_keep
        pts = [p0, ph[0], ph[1], ph[2]]
        self.chain_pts = getattr(self, 'chain_pts', {})
        self.chain_pts['thumb'] = [np.array(q, float) for q in pts]   # 2/12: CMC, MCP, IP, tip
        for k in range(3):
            self._seg(d, f'f_thumb_{k}', pts[k], pts[k + 1])
        if ckey is not None and not hit:
            self._finger_cache = (ckey, angles)
        self.skin_hands(d, side, palm, Rh)

    def skin_hands(self, d, side, palm, Rh):
        """26/11: the skin's hands. The offering side's palm and phalanges copy the twin's hand ('hand') and its f_* bodies; the other
        side's follow the hanging hand rigidly (their bind relative to the hanging hand's bind)."""
        if not USE_SKIN:
            return
        o = 'r' if side == 'l' else 'l'
        d.mocap_pos[self.ids[f'h{side}']] = palm
        d.mocap_quat[self.ids[f'h{side}']] = _qwxyz(Rh)
        for f in finger_names():
            n = f'f{side}_{f[2:]}'
            d.mocap_pos[self.ids[n]] = d.mocap_pos[self.ids[f]]
            d.mocap_quat[self.ids[n]] = d.mocap_quat[self.ids[f]]
        from scipy.spatial.transform import Rotation
        q = d.mocap_quat[self.ids['hang_hand']]
        Rg = Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
        pg = d.mocap_pos[self.ids['hang_hand']]
        for n, (p, R) in self.skin_rel.items():
            if n[1] == o:
                d.mocap_pos[self.ids[n]] = pg + Rg @ p
                d.mocap_quat[self.ids[n]] = _qwxyz(Rg @ R)
