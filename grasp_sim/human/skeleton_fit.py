#!/usr/bin/env python3
"""25/11/2026 (the user: "the person is better, but the motion of the hand and of the person walking is not right: it crumbles when it
moves"): the bones were placed one by one between their two keypoints, so a noisy or missing point tore a bone off the others. Here a
real chained skeleton: fixed bone lengths (the user's, median over the run), only the DIRECTIONS taken from the keypoints, smoothed in
time without lag (forward-backward), impossible turns dropped, and every bone hung on its parent (pelvis -> torso -> shoulders ->
elbows -> wrists -> palm -> fingers; pelvis -> knees -> ankles). Resampled from 10 Hz to 30 fps. Nothing can come apart.

  fit(t, kp3d) -> dict with t30 (M,), and per bone the start / end points (M, 3), plus the torso and head frames."""
import warnings
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

L_HAND, R_HAND = 91, 112
FINGER_CHAINS = [(1, 2, 3, 4), (5, 6, 7, 8), (9, 10, 11, 12), (13, 14, 15, 16), (17, 18, 19, 20)]   # thumb, index, middle, ring, little


def _unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.where(n > 1e-9, n, 1.0)


def _fill(x):
    """Fill NaN rows with the nearest valid one (hold before / after)."""
    x = x.copy()
    ok = np.isfinite(x).all(-1)
    if not ok.any():
        return x
    idx = np.where(ok)[0]
    for i in range(len(x)):
        if not ok[i]:
            x[i] = x[idx[np.argmin(np.abs(idx - i))]]
    return x


def _smooth(x, a, w=None):
    """Zero-phase exponential smoothing (forward then backward): no lag. w (N,) in [0, 1]: the keypoints' confidence; a frame moves
    the estimate by a * w (Motion-X++, 2025: the smoothing stronger where the detector is less sure)."""
    y = x.copy()
    g = np.full(len(y), a) if w is None else a * np.clip(np.nan_to_num(w), 0.15, 1.0)
    for i in range(1, len(y)):
        y[i] = y[i - 1] + g[i] * (y[i] - y[i - 1])
    for i in range(len(y) - 2, -1, -1):
        y[i] = y[i + 1] + g[i] * (y[i] - y[i + 1])
    return y


def _direction(K, a, b, max_turn_deg=60.0, alpha=0.35, W=None):
    """Unit direction a -> b over time: invalid or turning more than max_turn_deg in one frame (10 Hz) = dropped, filled, smoothed."""
    d = _unit(K[:, b] - K[:, a])
    d[~(np.isfinite(K[:, a]).all(-1) & np.isfinite(K[:, b]).all(-1))] = np.nan
    last = None
    for i in range(len(d)):
        if not np.isfinite(d[i]).all():
            continue
        if last is not None and np.degrees(np.arccos(np.clip(d[i] @ last, -1, 1))) > max_turn_deg:
            d[i] = np.nan
            continue
        last = d[i]
    return _unit(_smooth(_fill(d), alpha, None if W is None else np.minimum(W[:, a], W[:, b])))


def _length(K, a, b, default):
    v = np.linalg.norm(K[:, a] - K[:, b], axis=1)
    v = v[np.isfinite(v)]
    return float(np.median(v)) if len(v) > 10 else default


# COCO-WholeBody: the left <-> right pairs (body, feet, hands; the face is only used through the nose and the ears)
_PAIRS = [(1, 2), (3, 4), (5, 6), (7, 8), (9, 10), (11, 12), (13, 14), (15, 16), (17, 20), (18, 21), (19, 22)] + \
         [(L_HAND + k, R_HAND + k) for k in range(21)]


def unswap(t, K, turn_cost=3.0):
    """25/11 (the user: "the face or the hands are mounted backwards"; "moving to the other side of the robot it must turn"): in
    profile or from behind the whole-body tracker swaps left and right, so the shoulder line points the wrong way and every arm hangs
    from the other shoulder; the face (nose, ears), the hands, the walking direction and the robot (mostly looked at) then all sit
    BEHIND the shoulders. Two hypotheses per frame (labels as given / swapped), chosen over the whole run (Viterbi, a change costs
    turn_cost votes); the swapped frames get their left / right keypoints exchanged. Returns (K, frames swapped)."""
    N = len(t)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        sh, pel = _fill((K[:, 5] + K[:, 6]) / 2), _fill((K[:, 11] + K[:, 12]) / 2)
        up = _unit(_fill(_unit(sh - pel)))
        side = _unit(_fill(K[:, 5] - K[:, 6]))
        fwd = np.cross(up, -side)
        flat = lambda v: v * np.array([1.0, 1.0, 0.0])
        vote = np.zeros(N)
        for P, w in ((K[:, 0], 2.0), (np.nanmean(K[:, 3:5], 1), 1.0), (np.nanmean(K[:, [9, 10]], 1), 0.7)):
            d = flat(P - sh)
            ok = np.isfinite(d).all(-1) & (np.linalg.norm(d, axis=-1) > 0.02)
            vote[ok] += w * (_unit(d[ok]) * fwd[ok]).sum(-1)
        walk = flat(np.gradient(_smooth(pel, 0.3), t, axis=0))
        fast = np.linalg.norm(walk, axis=-1) > 0.25
        vote[fast] += (_unit(walk[fast]) * fwd[fast]).sum(-1)
        vote += 0.5 * (_unit(flat(-pel)) * fwd).sum(-1)
    vote = np.nan_to_num(vote)
    cost, back = np.array([-vote[0], vote[0]]), np.zeros((N, 2), int)
    for i in range(1, N):
        stay, switch = cost, cost[::-1] + turn_cost
        back[i] = np.where(stay <= switch, [0, 1], [1, 0])
        cost = np.minimum(stay, switch) + np.array([-vote[i], vote[i]])
    state = np.zeros(N, int)
    state[-1] = int(np.argmin(cost))
    for i in range(N - 1, 0, -1):
        state[i - 1] = back[i, state[i]]
    K = K.copy()
    sw = state == 1
    for a, b in _PAIRS:
        K[sw, a], K[sw, b] = K[sw, b].copy(), K[sw, a].copy()
    return K, int(sw.sum())


# joint limits [deg] (flexion min / max towards the palm, lateral +-): finger MCP 20 deg hyperextension / 90, PIP 0 / 110, DIP 0-5 / 80
# (clinical norms: MCP 10-20 / 90, PIP 0 / 100-120, DIP 0 / 60-90); the thumb's CMC wide, MCP -10 / 60, IP -15 / 80
FINGER_LIMITS = [(-20, 90, 20), (0, 110, 5), (-5, 80, 5)]
THUMB_LIMITS = [(-30, 60, 40), (-10, 60, 10), (-15, 80, 5)]


def _limit_chain(dirs, u0, x_ax, n_palm, limits):
    """Each segment's direction expressed in its parent's frame (along the parent, towards the palm, sideways), its flexion and its
    lateral angle clamped to the joint's range, rebuilt; returns the limited directions (each a hinge-like joint of the hand)."""
    u, out = u0, []
    for d, (fmin, fmax, lat) in zip(dirs, limits):
        n = _unit(np.cross(u, x_ax))
        n = n * np.where((n * n_palm).sum(-1, keepdims=True) < 0, -1.0, 1.0)     # the palm's side
        sd = _unit(np.cross(n, u))
        f = np.clip(np.arctan2((d * n).sum(-1), (d * u).sum(-1)), np.radians(fmin), np.radians(fmax))[:, None]
        l = np.clip(np.arcsin(np.clip((d * sd).sum(-1), -1, 1)), -np.radians(lat), np.radians(lat))[:, None]
        u = _unit(np.cos(l) * (np.cos(f) * u + np.sin(f) * n) + np.sin(l) * sd)
        out.append(u)
    return out


def _clamp_tilt(v, h, lat_ax, fwd_lim, back_lim, side_lim):
    """A unit 'up' vector v tilted at most fwd_lim towards h, back_lim away from it and side_lim sideways [deg]."""
    z = np.array([0.0, 0.0, 1.0])
    pitch = np.clip(np.arctan2((v * h).sum(-1), v[:, 2]), -np.radians(back_lim), np.radians(fwd_lim))[:, None]
    roll = np.clip(np.arcsin(np.clip((v * lat_ax).sum(-1), -1, 1)), -np.radians(side_lim), np.radians(side_lim))[:, None]
    return _unit(np.cos(roll) * (np.cos(pitch) * z + np.sin(pitch) * h) + np.sin(roll) * lat_ax)


# hand proportions (Buchholz, Armstrong & Goldstein, J. Biomech. 1992: segment lengths as fractions of the hand length HL), with the
# wrist keypoint at the wrist crease: wrist -> knuckle per finger, then the phalanges. Thumb: wrist -> CMC, metacarpal, proximal, distal
HAND_RATIOS = {1: [0.20, 0.251, 0.196, 0.158], 5: [0.42, 0.245, 0.143, 0.097], 9: [0.42, 0.266, 0.170, 0.108],
               13: [0.40, 0.244, 0.165, 0.107], 17: [0.37, 0.204, 0.117, 0.093]}


def lift_hands(kp2d, kp3d, score, Kcam, R, T, min_score=0.3):
    """25/11 (the user: "the fingers must follow the tracker's finger landmarks, they flutter at random"): a finger is a few pixels wide at
    the lab's distance, so the depth under a fingertip is often the background's and the per-point depth made the fingers jump by tens of
    cm. Here only the hand's depth comes from the camera (the median of its points near the hand, smoothed); each finger is rebuilt from
    the tracker's 2D landmarks with fixed bone lengths (HAND_RATIOS x the hand's length): the child joint is where its pixel's ray is one
    bone length from the parent (Taylor, CVIU 2000, single-view articulated reconstruction), the depth sign from the measured depth when
    it is plausible, else the previous frame's. Returns kp3d with the hand points replaced (base frame)."""
    fx, cx, fy, cy = Kcam[0], Kcam[2], Kcam[4], Kcam[5]
    out = kp3d.copy()
    N = len(kp2d)
    to_cam = lambda P: (P - T) @ R                                   # base -> camera (rows)
    ray = lambda uv: _unit(np.array([(uv[0] - cx) / fx, (uv[1] - cy) / fy, 1.0]))
    for hand, body_wr in ((L_HAND, 9), (R_HAND, 10)):
        idx = np.arange(hand, hand + 21)
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            zc = to_cam(kp3d[:, idx].reshape(-1, 3)).reshape(N, 21, 3)[:, :, 2]
            zc[score[:, idx] < min_score] = np.nan
            zh = np.nanmedian(zc, axis=1)
            zb = to_cam(kp3d[:, body_wr])[:, 2]
            zh = np.where(np.isfinite(zh), zh, zb)
            # the points within 6 cm of the hand's median depth vote again (the background ones out)
            zc[np.abs(zc - zh[:, None]) > 0.06] = np.nan
            zh2 = np.nanmedian(zc, axis=1)
        zh = np.where(np.isfinite(zh2), zh2, zh)
        good = np.isfinite(zh)
        if good.sum() < 5:
            continue
        zh = _smooth(_fill(zh[:, None]), 0.3)[:, 0]
        # the hand's length from the wrist -> middle knuckle 2D distance at the hand's depth (median over the run)
        d = np.linalg.norm(kp2d[:, hand + 9] - kp2d[:, hand], axis=1) * zh / fx
        ok = (score[:, hand] > min_score) & (score[:, hand + 9] > min_score)
        HL = float(np.clip(np.percentile(d[ok], 80) / 0.42, 0.16, 0.21)) if ok.sum() > 10 else 0.185
        sign = {}
        for i in range(N):
            if score[i, hand] < min_score or not np.isfinite(zh[i]):
                out[i, idx] = np.nan
                continue
            Pc = np.full((21, 3), np.nan)
            r0 = ray(kp2d[i, hand])
            Pc[0] = r0 * zh[i] / r0[2]
            for base, ratios in HAND_RATIOS.items():
                prev = Pc[0]
                for k, j in enumerate(range(base, base + 4)):
                    L = ratios[k] * HL
                    if score[i, hand + j] < min_score:
                        Pc[j] = np.nan
                        prev = None
                        break
                    r = ray(kp2d[i, hand + j])
                    s0 = float(r @ prev)
                    disc = s0 * s0 - float(prev @ prev) + L * L
                    if disc <= 0.0:
                        sc = s0
                    else:
                        roots = (s0 - np.sqrt(disc), s0 + np.sqrt(disc))
                        zm = zc[i, j]
                        pick = sign.get(j, 1)
                        if np.isfinite(zm):   # the other side only if the measured depth clearly says so (hysteresis: 1.5 cm)
                            e = [abs(rt * r[2] - zm) for rt in roots]
                            if e[1 - pick] + 0.015 < e[pick]:
                                pick = 1 - pick
                        sign[j] = pick
                        sc = roots[pick]
                    Pc[j] = r * sc
                    prev = Pc[j]
            out[i, idx] = Pc @ R.T + T
    return out


def _clamp_cone(v, axis, max_deg):
    """v turned towards axis so that their angle is at most max_deg."""
    c = (v * axis).sum(-1, keepdims=True)
    lim = np.cos(np.radians(max_deg))
    perp = _unit(v - c * axis)
    return np.where(c < lim, lim * axis + np.sqrt(1 - lim ** 2) * perp, v)


def fit(t, K, score=None, fps=30.0, min_score=0.3):
    """25/11 (the user, at 116 s: "it bends the wrong way" - there the person was out of the D455's view and the body was invented
    between the last pose before and the first after; "the fingers can't bend backwards either"): points below min_score dropped,
    the confidence weighting the smoothing, the body hidden while not seen (visible), and the anatomical limits: trunk 60 deg forward /
    15 back / 20 sideways, head 40 down / 25 up, turned at most 70 deg from the trunk, arm segments at most 15 deg behind the body,
    the fingers' and thumb's joint ranges (FINGER_LIMITS)."""
    N = len(t)
    K = K.copy()
    W = np.ones(K.shape[:2]) if score is None else np.where(np.isfinite(K).all(-1), score, 0.0)
    K[W < min_score] = np.nan
    W[W < min_score] = 0.0
    K, n_sw = unswap(t, K)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        sh_raw = np.nanmean(K[:, [5, 6]], axis=1)
        hip_raw = np.nanmean(K[:, [11, 12]], axis=1)
        w_tr = np.nanmean(W[:, [5, 6, 11, 12]], axis=1)
    seen = np.isfinite(sh_raw).all(-1)
    # visible: hidden on stretches of >= 0.5 s without the shoulders (out of the camera's view)
    visible = seen.copy()
    i = 0
    while i < N:
        if not seen[i]:
            j = i
            while j < N and not seen[j]:
                j += 1
            if t[min(j, N - 1)] - t[i] < 0.5:
                visible[i:j] = True
            i = j
        else:
            i += 1
    L = dict(torso=_length(K, 5, 11, 0.5), shoulder=_length(K, 5, 6, 0.36) / 2, hip=_length(K, 11, 12, 0.24) / 2,
             upper=_length(K, 6, 8, 0.28), fore=_length(K, 8, 10, 0.25), thigh=0.44, shin=0.43, neck=0.12)
    hip_raw = np.where(np.isfinite(hip_raw).all(-1, keepdims=True), hip_raw, sh_raw - np.array([0.0, 0.0, L['torso']]))  # hips unseen
    shoulders = _smooth(_fill(sh_raw), 0.35, w_tr)
    up = _unit(_smooth(_fill(_unit(sh_raw - hip_raw)), 0.3, w_tr))
    side = _direction(K, 6, 5, W=W)                              # right -> left shoulder
    side = _unit(side - (side * up).sum(-1, keepdims=True) * up)
    heading = _unit(np.cross([0.0, 0.0, 1.0], -side) * np.array([1.0, 1.0, 0.0]))   # the trunk's facing on the floor
    lat_ax = np.cross(heading, [0.0, 0.0, 1.0])                                        # towards the person's right
    up = _clamp_tilt(up, heading, lat_ax, 60.0, 15.0, 20.0)
    side = _unit(side - (side * up).sum(-1, keepdims=True) * up)
    right = -side
    fwd = np.cross(up, right)
    torso_R = np.stack([right, fwd, up], axis=-1)                 # columns: x = right, y = forward, z = up
    out = {}
    sh_c = shoulders
    pelvis = sh_c - up * L['torso']                              # the trunk hangs from the shoulders (the better seen end)
    out['torso'] = (pelvis, sh_c)
    palm_R, res_curl = {}, {}

    def in_front(dv, lim=-0.26):   # sin(15 deg): an arm segment can't point further behind the body
        a = (dv * fwd).sum(-1, keepdims=True)
        perp = _unit(dv - a * fwd)
        return np.where(a < lim, lim * fwd + np.sqrt(1 - lim ** 2) * perp, dv)

    for side_s, sgn, (sh, el, wr), hand in (('l', 1, (5, 7, 9), L_HAND), ('r', -1, (6, 8, 10), R_HAND)):
        p_sh = sh_c + sgn * side * L['shoulder']
        p_el = p_sh + in_front(_direction(K, sh, el, W=W)) * L['upper']
        p_wr = p_el + in_front(_direction(K, el, wr, W=W)) * L['fore']
        out[f'upper_arm_{side_s}'], out[f'forearm_{side_s}'] = (p_sh, p_el), (p_el, p_wr)
        # 25/11 (the user: "the fingers flutter, they don't look real"): at ~2 m a hand is ~30 px wide and single phalanges can't be
        # recovered. Hand synergies (Santello, Flanders & Soechting, J. Neurosci. 1998: a few coupled postures explain most of the hand's
        # shape): from the tracker's landmarks only what is reliable - the palm's orientation, how closed the hand is (all four fingers
        # together) and the thumb's - and an anatomical hand posed from them: knuckles fixed on the palm, MCP / PIP / DIP flexing together
        # within their ranges (Buchholz 1992 lengths), the wrist within flexion +-70 / deviation +-30 deg of the forearm
        hd = lambda a, b: _direction(K, hand + a, hand + b, max_turn_deg=80.0, alpha=0.3, W=W)
        fore = _unit(p_wr - p_el)
        y_p = hd(0, 9)
        y_p = _clamp_cone(y_p, fore, 70.0)
        x_p = hd(17, 5)
        x_p = _unit(x_p - (x_p * y_p).sum(-1, keepdims=True) * y_p)
        z_p = np.cross(x_p, y_p)
        n_palm = z_p if side_s == 'r' else -z_p        # the palm's side: right hand cross(index side, fingers), the left mirrored
        HL = 0.185
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            curls, wts = [], []
            for base in (5, 9, 13, 17):
                meta_d = _unit(K[:, hand + base] - K[:, hand])
                tip_d = _unit(K[:, hand + base + 3] - K[:, hand + base])
                ang = np.degrees(np.arccos(np.clip((meta_d * tip_d).sum(-1), -1, 1)))
                curls.append(np.clip(ang / 150.0, 0.0, 1.0))
                wts.append(np.minimum(W[:, hand + base], W[:, hand + base + 3]))
            curl = np.nanmedian(np.array(curls), axis=0)
            wc = np.nanmean(np.array(wts), axis=0)
            th = np.degrees(np.arccos(np.clip((_unit(K[:, hand + 2] - K[:, hand + 1]) * _unit(K[:, hand + 4] - K[:, hand + 2])).sum(-1), -1, 1)))
            tcurl = np.clip(th / 90.0, 0.0, 1.0)
        curl = np.clip(_smooth(_fill(curl[:, None]) if np.isfinite(curl).any() else np.full((N, 1), 0.2), 0.12, wc)[:, 0], 0.0, 1.0)
        tcurl = np.clip(_smooth(_fill(tcurl[:, None]) if np.isfinite(tcurl).any() else np.full((N, 1), 0.2), 0.12, W[:, hand + 4])[:, 0], 0.0, 1.0)
        out[f'palm_{side_s}'] = (p_wr + y_p * 0.05, p_wr + y_p * 0.05 + z_p * 0.01)
        palm_R[side_s] = np.stack([x_p, y_p, z_p], axis=-1)
        sx = 1.0   # x_p points from the little finger to the index
        knuck = {5: (0.032, 0.092), 9: (0.011, 0.097), 13: (-0.011, 0.092), 17: (-0.031, 0.082)}
        spread = {5: 6.0, 9: 0.0, 13: -5.0, 17: -12.0}
        rom = [(80.0, -10.0), (100.0, 0.0), (70.0, 0.0)]   # flexion at full curl / at open hand (MCP slightly extended)
        for base, (kx, ky) in knuck.items():
            k0 = p_wr + sx * kx * x_p + ky * y_p
            out[f'p{side_s}_0_{base}'] = (p_wr + sx * kx * 0.5 * x_p + 0.02 * y_p, k0)
            sp = np.radians(spread[base] * (1.0 - curl))[:, None]
            u = _unit(np.cos(sp) * y_p + np.sin(sp) * x_p)
            prev, ang = k0, np.zeros((N, 1))
            for k, (fmax, fmin) in enumerate(rom):
                ang = ang + np.radians(fmin + (fmax - fmin) * curl)[:, None]
                d = _unit(np.cos(ang) * u + np.sin(ang) * n_palm)
                nxt = prev + d * HAND_RATIOS[base][k + 1] * HL
                out[f'f{side_s}_{base + k}_{base + k + 1}'] = (prev, nxt)
                prev = nxt
        # the thumb (25/11, the user: "the thumb still dangles"): it lies along the index side of the palm, 18-30 deg away from the fingers and a
        # little towards the palm, and it bends ACROSS the palm (towards the little finger and the palm's side) as it closes: CMC 0-30,
        # MCP 10-50, IP 10-60 deg (each joint at rest already a little flexed, as in a relaxed hand)
        t0 = p_wr + 0.03 * x_p + 0.028 * y_p + 0.008 * n_palm
        out[f'p{side_s}_0_1'] = (p_wr + 0.012 * x_p + 0.005 * y_p, t0)
        ab = np.radians(18.0 + 12.0 * (1.0 - tcurl))[:, None]       # adducted at rest (18 deg), a little more open when the hand is open
        u = _unit(np.cos(ab) * y_p + np.sin(ab) * x_p + 0.45 * n_palm)
        across = _unit(-0.6 * x_p + 0.8 * n_palm)
        across = _unit(across - (across * u).sum(-1, keepdims=True) * u)
        prev, ang = t0, np.zeros((N, 1))
        for k, (a0, a1) in enumerate([(0.0, 30.0), (10.0, 50.0), (10.0, 60.0)]):
            ang = ang + np.radians(a0 + (a1 - a0) * tcurl)[:, None]
            d = _unit(np.cos(ang) * u + np.sin(ang) * across)
            nxt = prev + d * HAND_RATIOS[1][k + 1] * HL
            out[f'f{side_s}_{1 + k}_{2 + k}'] = (prev, nxt)
            prev = nxt
        res_curl[side_s] = curl
    for side_s, sgn in (('l', 1), ('r', -1)):
        p_hp = pelvis + sgn * side * L['hip']
        p_kn = p_hp + np.array([0.0, 0.0, -L['thigh']])               # standing legs, hung on the hips
        p_an = p_kn + np.array([0.0, 0.0, -L['shin']])
        out[f'thigh_{side_s}'], out[f'shin_{side_s}'] = (p_hp, p_kn), (p_kn, p_an)
        out[f'foot_{side_s}'] = (p_an + np.array([0.0, 0.0, -0.04]), p_an + np.array([0.0, 0.0, -0.04]) + heading * 0.2)
    # the head: tilted by the nose's height (40 down / 25 up from the trunk), turned towards the nose from the ears (<= 70 deg)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore')
        nose = _smooth(_fill(K[:, 0]), 0.35, W[:, 0])
        ears = _smooth(_fill(np.nanmean(K[:, 3:5], axis=1)), 0.35, np.nanmax(W[:, 3:5], axis=1))
    if not np.isfinite(nose).all():
        nose = sh_c + up * 0.22 + fwd * 0.08
    rel = nose - sh_c
    pitch = np.clip(np.arctan2((rel * fwd).sum(-1) - 0.08, (rel * up).sum(-1)), -np.radians(25), np.radians(40))[:, None]
    neck = _unit(np.cos(pitch) * up + np.sin(pitch) * fwd)
    face = nose - ears if np.isfinite(ears).all() else fwd
    face = _unit(face - (face * neck).sum(-1, keepdims=True) * neck)
    f0 = _unit(fwd - (fwd * neck).sum(-1, keepdims=True) * neck)
    yaw = np.arctan2((np.cross(f0, face) * neck).sum(-1), (f0 * face).sum(-1))
    yaw = np.clip(np.nan_to_num(yaw), -np.radians(70), np.radians(70))[:, None]
    yh = _unit(np.cos(yaw) * f0 + np.sin(yaw) * np.cross(neck, f0))
    head_R = np.stack([np.cross(yh, neck), yh, neck], axis=-1)
    out['neck'] = (sh_c, sh_c + neck * L['neck'])
    out['head'] = (sh_c + neck * L['neck'], sh_c + neck * (L['neck'] + 0.12))
    # resample at fps: positions linear, rotations slerp, visibility nearest
    t30 = np.arange(t[0], t[-1], 1.0 / fps)
    tc = np.clip(t30, t[0], t[-1])
    res = {'t30': t30, 'lengths': L, 'swapped_frames': n_sw,
           'visible': visible[np.clip(np.searchsorted(t, t30), 0, N - 1)]}
    for k, (a, b) in out.items():
        res[k] = (np.stack([np.interp(t30, t, a[:, j]) for j in range(3)], -1), np.stack([np.interp(t30, t, b[:, j]) for j in range(3)], -1))
    for k_, c_ in res_curl.items():
        res[f'curl_{k_}'] = np.interp(t30, t, c_)
    res['torso_R'] = Slerp(t, Rotation.from_matrix(torso_R))(tc).as_matrix()
    res['head_R'] = Slerp(t, Rotation.from_matrix(head_R))(tc).as_matrix()
    for k, Rk in palm_R.items():
        res[f'palm_R_{k}'] = Slerp(t, Rotation.from_matrix(Rk))(tc).as_matrix()
    return res
