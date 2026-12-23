"""Hand-aware grasp candidates and evaluator inputs of the H2R bench (.hand_tmp/h2r/bench/methods.py, 3-4/12/2026), for the
FR3 grasp node (grasp_pose_rl.py, 5/12/2026). The configuration that reached 80 % on the never-seen test2 objects
(evaluator gq5h8 + policy mm9) uses all of them:

  cupline   palm up: the thumb -> index/middle line of the cupped hand, the fingers closing across or along it
  edge      flat objects taken by their thickness where they stick out of the hand (the user, on the drop videos)
  palmaxis  the gripper coming along the palm -> object centre axis from the object's far side (the user's idea)
  boxside   the object's box taken horizontally from the side away from the hand (Turco et al., RA-P 2026, RGMC winners)
  parts     antipodal grasps on k-means parts with support on both sides (after Wu et al., Autonomous Robots 2025)
  recentre  every candidate re-centred on the object between the pads, turned when thinner, >= 1 cm deep (drop analysis)
  kp_obs    the evaluator also sees the tracker's 21 hand points (flag -2; Bi-Handover's assessment network sees them)
  vec_obs   and 8 points on the free stretch of the palm -> object axis (flag -3)

The hand is a `Hand`: its 21 points (MediaPipe order, base frame), the palm point and normal, and a distance of base-frame
points from its surface. The bench builds it from the simulator's hand (Hand.from_est), the node from its D405 skeleton
(Hand.from_skeleton: capsule bones, as the node's own hand checks). The functions are the bench's, unchanged apart from
reading the hand through this interface (checked equal on the bench's scenes: .hand_tmp/h2r/tools/check_handover_candidates.py).
"""
import os

import numpy as np

Z = np.array([0.0, 0.0, 1.0])
EDGE_CLEAR = float(os.environ.get('EDGE_CLEAR', 0.01))
PREGRASP_M = 0.12
_GRIPPER = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'fr3_gripper_points.npy')
GRIPPER_PTS = np.load(_GRIPPER) if os.path.exists(_GRIPPER) else None   # env2.GRIPPER_PTS: fingers + body, TCP frame
BONE_R = 0.009   # grasp_pose_base.BONE_R: the radius of a finger bone
BONES_21 = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9), (9, 10), (10, 11), (11, 12), (9, 13),
            (13, 14), (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19), (19, 20)]


class Hand:
    """kp (21, 3) base frame; p the palm point (the bench's est['hand_p']); normal the palm normal; dist(P) -> metres from
    the hand surface for base-frame points P (N, 3)."""

    def __init__(self, kp, p, normal, dist):
        self.kp, self.p, self.dist = np.asarray(kp, float), np.asarray(p, float), dist
        self.normal = None if normal is None else np.asarray(normal, float) / np.linalg.norm(normal)

    @classmethod
    def from_est(cls, est, normal, E):
        """The bench's hand (env2 scene dict)."""
        W = est['hand_p'] + E.hand_keypoints(est) @ est['hand_R'].T
        return cls(W, est['hand_p'], normal, lambda P: E.hand_dist(est, (np.asarray(P) - est['hand_p']) @ est['hand_R']))

    @classmethod
    def from_skeleton(cls, kp, palm_p, normal, surface=None):
        """The node's hand: the 21 D405 skeleton points (base frame; rows with NaN take the median of the others' depth
        offset, i.e. the hand's median point), the palm point and normal of the tracker; distance = the nearest bone capsule
        (BONE_R), or the nearest seen hand surface point when `surface` (N, 3) is given, whichever is smaller."""
        kp = np.array(kp, float)
        bad = ~np.isfinite(kp).all(1)
        if bad.all():
            return None
        if bad.any():
            kp[bad] = np.nanmedian(kp[~bad], 0)
        A = kp[[a for a, _ in BONES_21]]
        B = kp[[b for _, b in BONES_21]]
        tree = None
        if surface is not None and len(surface) >= 10:
            from scipy.spatial import cKDTree
            tree = cKDTree(surface)

        def dist(P):
            P = np.atleast_2d(np.asarray(P, float))
            AB = B - A
            t = np.clip(np.einsum('nmk,mk->nm', P[:, None] - A[None], AB) / np.maximum((AB * AB).sum(1), 1e-12), 0, 1)
            d = np.linalg.norm(P[:, None] - (A[None] + t[..., None] * AB[None]), axis=2).min(1) - BONE_R
            if tree is not None:
                d = np.minimum(d, tree.query(P)[0])
            return d

        return cls(kp, palm_p, normal, dist)


def hand_clearance(hand, p, R):
    """env2.hand_clearance: the smallest distance of the gripper from the hand between the pregrasp and the grasp pose."""
    best = np.inf
    for s in np.linspace(1.0, 0.0, 7):
        P = GRIPPER_PTS @ R.T + p - s * PREGRASP_M * R[:, 2]
        best = min(best, float(hand.dist(P).min()))
    return best


def _acts(poses, cv, A, RL):
    if not poses:
        return np.zeros((0, RL.ACT_DIM))
    return RL.action_of_batch([p for p, _ in poses], [R for _, R in poses], cv, A)


# ------------------------------------------------------------ edge (4/12)
def edge_poses(P, hand, max_open=0.08, margin=0.012, step_deg=30):
    """Flat objects taken by their THICKNESS: the thin axis (PCA's smallest); if it fits the opening and the object is flat
    (its other sides >= 1.5x the thickness and >= 5 cm) the gripper comes in the object's plane from outside every step_deg,
    the fingers across the thickness, the pads 1.2 / 2 / 3 cm inside the edge; kept where the whole gripper stays EDGE_CLEAR
    from the hand and not coming from beyond the object (away from the robot)."""
    if len(P) < 30:
        return []
    dh = hand.dist(P)   # the mask bleeds onto the hand: points within 6 mm of it out
    P = P[dh > 0.006] if (dh > 0.006).sum() >= 30 else P
    Q = P
    c = Q.mean(0)
    _, sv, Vt = np.linalg.svd(Q - c, full_matrices=False)
    t_ax = Vt[2]
    ext = [float(np.subtract(*np.percentile(Q @ v, [96, 4]))) for v in Vt]
    thick = ext[2]
    if thick > max_open - margin or ext[1] < max(1.5 * thick, 0.05):
        return []
    mid = c + 0.5 * (np.percentile(Q @ t_ax, 96) + np.percentile(Q @ t_ax, 4) - 2 * c @ t_ax) * t_ax
    u0 = Vt[0]
    u1 = np.cross(t_ax, u0)
    out = []
    for th in np.radians(np.arange(0, 360, step_deg)):
        u = np.cos(th) * u0 + np.sin(th) * u1
        if -u @ (c / max(np.linalg.norm(c), 1e-9)) < -0.3:
            continue
        s_edge = float(np.percentile(Q @ u, 98))
        for inside in (0.012, 0.02, 0.03):
            p = mid + (s_edge - mid @ u - inside) * u
            ap = -u
            y = t_ax - (t_ax @ ap) * ap
            y /= np.linalg.norm(y)
            R = np.column_stack([np.cross(y, ap), y, ap])
            if hand_clearance(hand, p, R) < EDGE_CLEAR:
                continue
            out.append((p, R))
    return out


def edge_actions(obs, cv, A, hand, RL):
    return _acts(edge_poses(RL._obj_points(obs, cv, A), hand), cv, A, RL)


# ------------------------------------------------------------ evaluator inputs (4/12)
def kp_obs(obs, hand, cv, A):
    """The observation with the 21 hand points added (frame A, x10, flag -2) for the evaluator (kp=1)."""
    return np.vstack([obs, np.c_[((hand.kp - cv) @ A) * 10.0, np.full(len(hand.kp), -2.0)].astype(np.float32)])


def palm_axis(hand, P):
    """The palm centre (wrist + 4 MCPs), the object's centre (the seen points' median) and the unit vector between them."""
    palm = hand.kp[[0, 5, 9, 13, 17]].mean(0)
    c = np.median(P, 0)
    v = c - palm
    return palm, c, v / max(np.linalg.norm(v), 1e-9)


def vec_obs(obs, hand, cv, A, RL):
    """8 points on the free stretch of the palm -> object axis (frame A, x10, flag -3), from the palm to 1 cm short of the
    first seen object point along it."""
    P = RL._obj_points(obs, cv, A)
    if len(P) < 10:
        return obs
    palm, c, v = palm_axis(hand, P)
    t_end = max(float(np.min((P - palm) @ v)) - 0.01, 0.0)
    L = palm[None] + np.linspace(0, 1, 8)[:, None] * (t_end * v)[None]
    return np.vstack([obs, np.c_[((L - cv) @ A) * 10.0, np.full(len(L), -3.0)].astype(np.float32)])


# ------------------------------------------------------------ palm -> object axis (4/12, the user)
def palmaxis_poses(P, hand, max_open=0.08, margin=0.012):
    """The gripper along the palm -> object axis from the object's far side (approach -v), through the centre and shifted
    1/8 and 1/4 of the object's depth towards the fingers, closing across v every 30 deg where the object fits."""
    palm, c, v = palm_axis(hand, P)
    ap = -v
    t0 = np.cross(ap, Z if abs(ap @ Z) < 0.9 else np.array([1.0, 0, 0]))
    t0 /= np.linalg.norm(t0)
    depth = float(np.ptp(P @ v))
    out = []
    for a in np.radians(np.arange(0, 180, 30)):
        y = np.cos(a) * t0 + np.sin(a) * np.cross(ap, t0)
        if np.ptp(P @ y) > max_open - margin:
            continue
        for s in (0.0, 0.25, 0.5):
            out.append((c + s * 0.5 * depth * v, np.column_stack([np.cross(y, ap), y, ap])))
    return out


def palmaxis_actions(obs, cv, A, hand, RL):
    P = RL._obj_points(obs, cv, A)
    if len(P) < 10:
        return np.zeros((0, RL.ACT_DIM))
    return _acts(palmaxis_poses(P, hand), cv, A, RL)


# ------------------------------------------------------------ boxside (Turco et al. 2026)
def boxside_poses(P, hand, max_open=0.08, margin=0.012):
    """The object's axis-aligned box, the gripper horizontal from the robot towards its centre, the height shifted 0, 1/4,
    1/3 of the box AWAY from the hand; lateral when the box fits across, a vertical pinch when its height does; the approach
    0 / +-15 deg about the vertical; from straight above too when the palm is below."""
    lo, hi = np.percentile(P, 2, axis=0), np.percentile(P, 98, axis=0)
    c, ext = 0.5 * (lo + hi), hi - lo
    hz = hand.p[2] - c[2]
    away = -1.0 if hz > 0 else 1.0
    out = []
    base = np.r_[c[:2], 0.0]
    a0 = base / max(np.linalg.norm(base), 1e-9)
    for yaw in np.radians([0.0, 15.0, -15.0]):
        ap = np.array([np.cos(yaw) * a0[0] - np.sin(yaw) * a0[1], np.sin(yaw) * a0[0] + np.cos(yaw) * a0[1], 0.0])
        side = np.cross(Z, ap)
        w_side = float(np.ptp(P @ side))
        for frac in (0.0, 0.25, 1.0 / 3.0):
            p = c + away * frac * ext[2] * Z
            if w_side <= max_open - margin:
                out.append((p, np.column_stack([np.cross(side, ap), side, ap])))
            if ext[2] <= max_open - margin and frac == 0.0:
                out.append((c.copy(), np.column_stack([np.cross(Z, ap), Z, ap])))
    if away > 0:
        ap = -Z
        for y in (np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), np.array([1.0, 1.0, 0]) / np.sqrt(2), np.array([1.0, -1.0, 0]) / np.sqrt(2)):
            if np.ptp(P @ y) <= max_open - margin:
                out.append((c, np.column_stack([np.cross(y, ap), y, ap])))
    return out


def boxside_actions(obs, cv, A, hand, RL):
    P = RL._obj_points(obs, cv, A)
    if len(P) < 10:
        return np.zeros((0, RL.ACT_DIM))
    return _acts(boxside_poses(P, hand), cv, A, RL)


# ------------------------------------------------------------ parts (after Wu et al. 2025)
def parts_poses(P, k_parts=6, max_open=0.08, margin=0.012, top=24):
    """k-means parts + the whole; per part its principal axes; an antipodal grasp along each axis that fits the opening, with
    support on both ends and no object point in the fingers' way in, scored flat contacts x near the centre of mass."""
    from scipy.cluster.vq import kmeans2
    from scipy.spatial import cKDTree
    if len(P) < 30:
        return []
    com = P.mean(0)
    tree = cKDTree(P)
    try:
        _, lab = kmeans2(P, min(k_parts, len(P) // 15), seed=1, minit='++')
    except Exception:  # noqa: BLE001
        lab = np.zeros(len(P), int)
    groups = [P[lab == i] for i in np.unique(lab)] + [P]
    out = []
    for G in groups:
        if len(G) < 15:
            continue
        c = G.mean(0)
        _, _, Vt = np.linalg.svd(G - c, full_matrices=False)
        for ax in Vt:
            s = (G - c) @ ax
            lo, hi = np.percentile(s, 2), np.percentile(s, 98)
            if hi - lo > max_open - margin or hi - lo < 0.005:
                continue
            mid = c + 0.5 * (lo + hi) * ax
            ends = [mid + lo * ax - 0.5 * (lo + hi) * ax, mid + hi * ax - 0.5 * (lo + hi) * ax]
            sup = [len(tree.query_ball_point(e, 0.006)) for e in ends]
            if min(sup) < 5:
                continue
            flat = 1.0
            for e in ends:
                nb = P[tree.query_ball_point(e, 0.012)]
                if len(nb) >= 6:
                    ev = np.linalg.eigvalsh(np.cov((nb - nb.mean(0)).T))
                    flat *= float(np.exp(-(ev[0] / max(ev.sum(), 1e-12)) / 0.05))
            score = flat * float(np.exp(-np.linalg.norm(mid - com) ** 2 / 0.03 ** 2))
            perp = np.cross(ax, Z if abs(ax @ Z) < 0.9 else np.array([1.0, 0, 0]))
            perp /= np.linalg.norm(perp)
            for th in np.radians(np.arange(0, 360, 30)):
                ap = np.cos(th) * perp + np.sin(th) * np.cross(ax, perp)
                if ap @ (mid / max(np.linalg.norm(mid), 1e-9)) < -0.2:
                    continue
                R = np.column_stack([np.cross(ax, ap), ax, ap])
                Gp = (P - mid) @ R
                way = (np.abs(Gp[:, 0]) < 0.0105) & (np.abs(np.abs(Gp[:, 1]) - (max_open / 2 + 0.01)) < 0.01) & (Gp[:, 2] < 0) & (Gp[:, 2] > -0.06)
                if way.any():
                    continue
                out.append((score, mid, R))
    out.sort(key=lambda x: -x[0])
    return [(p, R) for _, p, R in out[:top]]


def parts_actions(obs, cv, A, RL):
    return _acts(parts_poses(RL._obj_points(obs, cv, A)), cv, A, RL)


# ------------------------------------------------------------ recentre (4/12, the drop analysis)
def refine_actions(obs, cv, A, acts, RL, margin=0.015, min_depth=0.010):
    """Each candidate moved along y onto the object between the pads, turned 90 deg about the approach when that side is
    thinner and the opening is short of margin, moved forward to min_depth past the first surface; only the changed ones."""
    P = RL._obj_points(obs, cv, A)
    if len(P) < 10 or not len(acts):
        return np.zeros((0, RL.ACT_DIM))
    pw, Rw = RL.grasp_poses(acts, cv, A)

    def slab(p, R):
        G = (P - p) @ R
        return G[(np.abs(G[:, 0]) < 0.0105) & (G[:, 2] > -0.045) & (G[:, 2] < 0.01) & (np.abs(G[:, 1]) < 0.06)]

    out_p, out_R = [], []
    for p, R in zip(pw, Rw):
        best = None
        for turn in (False, True):
            R2 = np.column_stack([R[:, 1], -R[:, 0], R[:, 2]]) if turn else R
            g = slab(p, R2)
            if len(g) < 5:
                continue
            p2 = p + float(np.median(g[:, 1])) * R2[:, 1]
            g = slab(p2, R2)
            ext = float(np.ptp(g[:, 1])) if len(g) >= 3 else 0.0
            if best is None or ext < best[0] - 0.005:
                best = (ext, p2, R2, turn)
            if ext <= 0.08 - margin:
                break
        if best is None:
            continue
        ext, p2, R2, turn = best
        G = (P - p2) @ R2
        ax = G[(np.abs(G[:, 0]) < 0.012) & (np.abs(G[:, 1]) < 0.012)]
        if len(ax):
            depth = -float(ax[:, 2].min())
            if depth < min_depth:
                p2 = p2 + (min_depth - depth) * R2[:, 2]
        if turn or np.linalg.norm(p2 - p) > 0.002:
            out_p.append(p2)
            out_R.append(R2)
    if not out_p:
        return np.zeros((0, RL.ACT_DIM))
    return RL.action_of_batch(out_p, out_R, cv, A)


# ------------------------------------------------------------ cupline (3/12, the KUKA's thumb-index rule)
def cupline_actions(obs, cv, A, hand, RL):
    """Palm up: the thumb tip -> index/middle tips line; the fingers closing across it and along it, the approach into the
    palm or tilted 20 / 40 deg about the line; the TCP 1.5 / 3 / 4.5 cm past the first surface, on the centre and 1 cm to
    either side along the line; the fingertips kept 1 cm off the palm."""
    P = RL._obj_points(obs, cv, A)
    if len(P) < 10 or hand.normal is None:
        return np.zeros((0, RL.ACT_DIM))
    W = hand.kp
    n = hand.normal
    ap0 = -n
    u = W[4] - 0.5 * (W[8] + W[12])
    axis = u - (u @ ap0) * ap0
    if np.linalg.norm(axis) < 1e-3:
        return np.zeros((0, RL.ACT_DIM))
    axis /= np.linalg.norm(axis)
    palm = hand.p + 0.012 * n
    c = P.mean(0)
    poses = []
    for t, along in [(t, al) for t in np.radians([0.0, 20.0, -20.0, 40.0, -40.0]) for al in (False, True)]:
        g = np.cross(axis, ap0)
        ap = np.cos(t) * ap0 + np.sin(t) * g
        y = axis - (axis @ ap) * ap if along else np.cross(ap, axis)
        y /= np.linalg.norm(y)
        R = np.column_stack([np.cross(y, ap), y, ap])
        s = P @ ap
        top = np.percentile(s, 2)
        cl = c - (c @ ap) * ap
        for d in (0.015, 0.03, 0.045):
            for o in (0.0, 0.01, -0.01):
                p = cl + (top + d) * ap + o * axis
                if (p + RL.TIP_PAST_TCP * ap - palm) @ n < 0.01:
                    continue
                poses.append((p, R))
    return _acts(poses, cv, A, RL)


def h2r_candidates(obs, cv, A, hand, RL, up, acts, which, kinds=None):
    """The bench's OursRL.candidates order: cupline (palm up), boxside, parts, palmaxis, edge prepended to `acts` (kinds: the
    origin of each, for the node's log); the caller adds its own geometric ones and then recentre (refine_actions) on the
    whole list. -> (acts, kinds)"""
    acts = list(acts)
    kinds = list(kinds) if kinds is not None and len(kinds) == len(acts) else ['?'] * len(acts)
    if 'cupline' in which and up and hand is not None:
        e = cupline_actions(obs, cv, A, hand, RL)
        acts, kinds = list(e) + acts, ['cupline'] * len(e) + kinds
    if 'boxside' in which and hand is not None:
        e = boxside_actions(obs, cv, A, hand, RL)
        acts, kinds = list(e) + acts, ['boxside'] * len(e) + kinds
    if 'parts' in which:
        e = parts_actions(obs, cv, A, RL)
        acts, kinds = list(e) + acts, ['parts'] * len(e) + kinds
    if 'palmaxis' in which and hand is not None:
        e = palmaxis_actions(obs, cv, A, hand, RL)
        acts, kinds = list(e) + acts, ['palmaxis'] * len(e) + kinds
    if 'edge' in which and hand is not None:
        e = edge_actions(obs, cv, A, hand, RL)
        acts, kinds = list(e) + acts, ['edge'] * len(e) + kinds
    return acts, kinds


# ------------------------------------------------------------ temporal choice (7/12/2026, H2R bench methods.OursRL._choose_temporal)
class StableChoice:
    """11/12/2026 (the user: "the correct grasp is not always from above; so that the grasps do not jump all the time, take the one
    that on average stays the same or similar"): the choice goes to the FAMILY of grasps that keeps coming back over the last
    window_s, whatever its direction, not to the best of each single frame.
      vote      a candidate's support = the mean over the window's frames of its best neighbour there: score x similarity
                (turn: gaussian sigma_deg, the gripper's 180 deg symmetry removed; position relative to the palm: sigma_m); a frame
                without a similar grasp counts 0, so one lucky frame cannot win (mode seeking, as mean shift: Comaniciu & Meer,
                PAMI 2002, on poses); the frames weigh exp(-age / tau_s); mix = the votes' share against this frame's score (the
                votes alone took grasps of 0.65 where the frame's best was 0.86: the dumps of 11/12)
      bonus     a soft preference per candidate (the user's tiers: from the side / from above by the object's shape) added to the
                score in the votes: a shape read wrong in one frame is averaged out, where the hard caps of tier_rule flipped
      keep      the family chosen before stays unless another has support > its own + margin, or it is gone for lost_s
    order(): the candidates' new order, the chosen family first; the scores are not raised."""

    def __init__(self, window_s=1.5, sigma_deg=20.0, sigma_m=0.02, margin=0.2, lost_s=0.5, top=24, max_gap_s=1.0, tau_s=0.6, mix=0.3):
        self.w, self.sr, self.sm = float(window_s), np.radians(float(sigma_deg)), float(sigma_m)
        self.margin, self.lost, self.top, self.gap = float(margin), float(lost_s), int(top), float(max_gap_s)
        self.tau, self.mix = float(tau_s), float(mix)
        self.hist, self.cur, self.t_seen = [], None, None
        self.switches = 0

    def _sim(self, Pa, Ra, Pb, Rb):
        """(n, m) similarity of two sets of grasps."""
        c1 = np.einsum('nij,mij->nm', Ra, Rb)                                  # trace(Ra^T Rb)
        c2 = np.einsum('nij,mij->nm', Ra, Rb * np.array([-1.0, -1.0, 1.0]))    # turned 180 deg about the approach: the same grasp
        ang = np.arccos(np.clip((np.maximum(c1, c2) - 1.0) / 2.0, -1.0, 1.0))
        d = np.linalg.norm(Pa[:, None] - Pb[None], axis=2)
        return np.exp(-0.5 * (ang / self.sr) ** 2 - 0.5 * (d / self.sm) ** 2)

    def order(self, score, pw, Rw, palm, t, bonus=None):
        q = np.asarray(score, np.float64)
        if not len(q):
            return np.zeros(0, int)
        v = q + (0.0 if bonus is None else np.asarray(bonus, np.float64))
        P, R = np.asarray(pw, np.float64) - np.asarray(palm, np.float64), np.asarray(Rw, np.float64)
        if self.hist and (t < self.hist[-1][0] or t - self.hist[-1][0] > self.gap):   # another offer: start again
            self.hist, self.cur, self.t_seen = [], None, None
        k = np.argsort(-v)[:self.top]
        self.hist = [h for h in self.hist if t - h[0] <= self.w] + [(t, P[k], R[k], v[k])]
        sup = np.zeros(len(q))
        wt = np.exp(-(t - np.array([h[0] for h in self.hist])) / self.tau)   # the recent frames (nearer, better seen) count more
        for w_, (_, Ph, Rh, vh) in zip(wt, self.hist):
            sup += w_ * (self._sim(P, R, Ph, Rh) * np.maximum(vh, 0.0)[None]).max(1)
        sup = self.mix * sup / wt.sum() + (1.0 - self.mix) * v   # the votes and this frame's own score
        best = int(np.argmax(sup))
        if self.cur is not None:
            near = self._sim(P, R, self.cur[0][None], self.cur[1][None])[:, 0] >= 0.5
            if near.any():
                i = int(np.flatnonzero(near)[np.argmax(sup[near])])
                self.t_seen = t
                if sup[best] <= sup[i] + self.margin:
                    best = i
            elif self.t_seen is not None and t - self.t_seen < self.lost:
                # the family is missing from this frame only: the closest to it, not a jump
                best = int(np.argmax(self._sim(P, R, self.cur[0][None], self.cur[1][None])[:, 0] * 1e3 + sup * 1e-3))
                fam = self._sim(P, R, P[best][None], R[best][None])[:, 0] >= 0.5
                return np.lexsort((-sup, ~fam))
        new = (P[best], R[best])
        if self.cur is not None and self._sim(new[0][None], new[1][None], self.cur[0][None], self.cur[1][None])[0, 0] < 0.5:
            self.switches += 1
        self.cur, self.t_seen = new, t
        fam = self._sim(P, R, P[best][None], R[best][None])[:, 0] >= 0.5
        o = np.lexsort((-sup, ~fam))
        return np.r_[best, o[o != best]]

    @staticmethod
    def rescore(score, order):
        """The published scores in that order: never raised, the later ones capped under the ones before."""
        q = np.asarray(score, np.float64).copy()
        c = np.minimum.accumulate(q[order]) - 1e-5 * np.arange(len(order))   # no ties (published as float32)
        q[order] = c
        return q


class TemporalMemory:
    """The grasp choice over the frames of the approach, as the H2R bench's temporal=1 / lockn / fsafe / fslow (7/12): with the
    30 frames the robot really sees (KUKA lab bags: 60-90 D405 masks in the last 3 s), one noisy frame must not decide.
      memory     the tk best grasps of a frame (palm-relative: they move with the hand) join the next frame's candidates and are
                 scored again; their score = the mean of their last 3 frames, + hyst for the current best (no jumps between
                 configurations for a fluctuation)
      lockn      a grasp seen in n < lockn frames is published at score x n / lockn (8/12): the executor's score lock takes
                 a consensus; a single frame only near the end of its decaying threshold
      fsafe      a grasp published below the lock score (an unsure one) must keep fsafe more from the hand (gap from the
      fslow      21 points), fsafe + fslow below 0.5; else its published score is cut to 1 %
    Bench (val + test2, real tracker + real mask, gq5d2): memory + 3-view lock: held 83.0, locked grasps' contacts 0.3 %."""

    def __init__(self, tk=8, hyst=0.05, lockn=1, lock=0.9, fsafe=0.0, fslow=0.0, gap=0.025, max_age_s=1.0):
        self.tk, self.hyst, self.lockn, self.lock = int(tk), float(hyst), int(lockn), float(lock)
        self.fsafe, self.fslow, self.gap, self.max_age_s = float(fsafe), float(fslow), float(gap), float(max_age_s)
        self.mem, self.t = [], None

    def candidates(self, palm, cv, A, RL, t):
        """The remembered grasps as actions of this frame (empty if the memory is stale or there is no palm)."""
        if palm is None or self.t is None or t - self.t > self.max_age_s or not self.mem:
            self.mem = [] if (self.t is None or t - self.t > self.max_age_s) else self.mem
            return np.zeros((0, RL.ACT_DIM))
        P = np.array([palm + m['p_rel'] for m in self.mem])
        R = np.array([m['R'] for m in self.mem])
        return RL.action_of_batch(P, R, cv, A)

    def origins(self, n):
        """Where the first n remembered grasps were first proposed ('' if not known)."""
        return [m.get('kind', '') for m in self.mem[:n]]

    def update(self, score, i_mem0, n_mem, acts, cv, A, RL, palm, t, hand=None, kinds=None):
        """score (n,) of this frame's candidates (the remembered ones at i_mem0 ... i_mem0 + n_mem) -> the published scores."""
        q = np.asarray(score, np.float64).copy()
        seen = np.ones(len(q), int)
        hist = {}
        for k, m in enumerate(self.mem[:n_mem]):
            j = i_mem0 + k
            s = (m['s'] + [float(q[j])])[-3:]
            hist[j] = s
            seen[j] = m['n'] + 1
            q[j] = float(np.mean(s)) + (self.hyst if m.get('cur') else 0.0)
        pub = q.copy()
        if self.lockn > 1:
            # 8/12 (twin T2: 15 of 26 locks at 0.89, median lock 2.1 s instead of 1.2): published at lock - 0.01, a grasp seen once
            # was taken anyway as soon as the executor's threshold decayed below 0.9 (lock_score_hold_s 2 s): only later. Now its
            # score is scaled by seen / lockn: a single frame needs the threshold near its floor (the bench's forced fallback,
            # where the consensus of grasps seen >= 2 times wins), a consensus of lockn frames is published as it is
            pub = np.where(seen < self.lockn, pub * np.minimum(1.0, seen / float(self.lockn)), pub)
        pw, Rw = RL.grasp_poses(np.asarray(acts), cv, A)
        if hand is not None and (self.fsafe > 0.0 or self.fslow > 0.0):
            for j in np.argsort(-pub)[:30]:
                if pub[j] >= self.lock:
                    continue
                dm = self.fsafe + (self.fslow if q[j] < 0.5 else 0.0)
                if dm > 0.0 and hand_clearance(hand, pw[j], Rw[j]) < self.gap + dm:
                    pub[j] *= 0.01
        if palm is not None:
            new = []
            for r_, j in enumerate(np.argsort(-pub)[:self.tk]):
                new.append(dict(p_rel=pw[j] - palm, R=Rw[j], s=list(hist.get(j, [float(q[j])])), n=int(seen[j]), cur=r_ == 0,
                                kind='' if kinds is None else str(kinds[j]).replace('memory:', '')))
            self.mem, self.t = new, t
        return pub
