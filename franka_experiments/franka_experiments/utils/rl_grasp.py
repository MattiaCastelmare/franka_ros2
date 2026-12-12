"""Grasp-choice policy learned with RL in simulation (.hand_tmp/rl_grasp, env2.py + train.py, 1/11/2026): the observation,
the network and the action -> grasp mapping, shared by the pose node (scripts/handover_grasp_rl.py) and the training code.

  obs     N_OBJ object points + N_CTX context points (the non-object depth points within CONTEXT_M of the object: the giver's
          hand), base frame, centred on the object centroid and turned into the approach frame A (x: robot base -> object,
          horizontal; z up), x10, a 4th column +1 object / -1 context
  policy  PointNet (shared per-point MLP, max pooling) -> Gaussian over 6 actions in [-1, 1]
  action  TCP offset from the centroid (+-5 cm, frame A), approach azimuth (+-90 deg about +x_A), elevation (-30..90 deg,
          90 = from above), roll about the approach (+-90 deg): Franka TCP pose (z approach, y closing)
"""

import numpy as np
import torch
import torch.nn as nn

N_OBJ, N_CTX, OBS_DIM, ACT_DIM = 256, 128, 4, 6
CONTEXT_M = 0.12  # training: env2 RL_CONTEXT_M=0.12 (the whole gripper body sees the hand it could touch)
Z = np.array([0.0, 0.0, 1.0])


class Policy(nn.Module):
    def __init__(self):
        super().__init__()
        self.enc = nn.Sequential(nn.Conv1d(OBS_DIM, 64, 1), nn.ReLU(), nn.Conv1d(64, 128, 1), nn.ReLU(),
                                 nn.Conv1d(128, 256, 1))
        self.pi = nn.Sequential(nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, ACT_DIM))
        self.v = nn.Sequential(nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, 1))
        self.log_std = nn.Parameter(torch.full((ACT_DIM,), -0.5))

    def forward(self, obs):
        h = self.enc(obs.transpose(1, 2)).max(2).values
        return self.pi(h), self.log_std.expand(len(obs), -1), self.v(h).squeeze(1)


def frame_A(c):
    x = np.r_[c[:2], 0.0]
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(Z, x), Z])


def observation(obj_pts, ctx_pts, rng):
    """(obs (N_OBJ + N_CTX, 4) float32, centroid, frame A) from object and context points in the base frame."""
    cv = obj_pts.mean(0)
    A = frame_A(cv)

    def sample(pts, k, flag):
        if not len(pts):
            return np.zeros((k, 4), np.float32)
        idx = rng.choice(len(pts), k, replace=len(pts) < k)
        return np.c_[((pts[idx] - cv) @ A) * 10.0, np.full(k, flag)].astype(np.float32)

    return np.vstack([sample(obj_pts, N_OBJ, 1.0), sample(ctx_pts, N_CTX, -1.0)]), cv, A


def context_points(obj_pts, other_pts):
    """The other points within CONTEXT_M of the object (of a subsample of it). 4/11: a KD-tree on the ~150 object points
    instead of the brute-force distances (191 ms -> a few ms on 40 000 points of a D405 crop: the pose node was not real time)."""
    if not len(other_pts):
        return other_pts
    sub = obj_pts[::max(1, len(obj_pts) // 150)]
    if CONTEXT_CPU_MAX and len(other_pts) > CONTEXT_CPU_MAX:
        # 4/11 night: the observation samples N_CTX of these uniformly, so a uniform subset keeps its distribution; on the
        # CPU the GPU queue (shared with the tracker and the detector) is not waited for (5-7 ms in the node on the bag)
        other_pts = other_pts[::int(np.ceil(len(other_pts) / CONTEXT_CPU_MAX))]
    if CONTEXT_CPU_MAX:
        from scipy.spatial import cKDTree
        d, _ = cKDTree(sub).query(other_pts, k=1, distance_upper_bound=CONTEXT_M)
        return other_pts[d < CONTEXT_M]
    if torch.cuda.is_available():  # on the GPU: ~1 ms (the KD-tree on the CPU: 5-15 ms in the node)
        o = torch.as_tensor(other_pts, dtype=torch.float32, device='cuda')
        d = torch.cdist(o, torch.as_tensor(sub, dtype=torch.float32, device='cuda')).min(1).values
        return other_pts[(d < CONTEXT_M).cpu().numpy()]
    from scipy.spatial import cKDTree
    d, _ = cKDTree(sub).query(other_pts, k=1, distance_upper_bound=CONTEXT_M)
    return other_pts[d < CONTEXT_M]


CONTEXT_CPU_MAX = 0  # > 0: context on the CPU on at most this many points (node parameter context_cpu_max, 4/11)
OFFSET_M = 0.05  # TCP offset range from the visible centroid (node parameter offset_m; training RL_OFFSET_M, 3/11: 0.08)


def grasp_pose(action, cv, A):
    """TCP position and rotation (columns x, y closing, z approach) in the base frame."""
    a = np.clip(action, -1.0, 1.0)
    p = cv + A @ (OFFSET_M * a[:3])
    az, el, roll = np.radians(90.0 * a[3]), np.radians(30.0 + 60.0 * a[4]), np.radians(90.0 * a[5])
    ap = A @ np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)])
    ref = Z if abs(ap @ Z) < 0.95 else A[:, 1]
    y0 = np.cross(ap, ref)
    y0 /= np.linalg.norm(y0)
    y = np.cos(roll) * y0 + np.sin(roll) * np.cross(ap, y0)
    return p, np.column_stack([np.cross(y, ap), y, ap])


WIDTH_MARGIN = 0.05  # training RL_WIDTH_MARGIN: 2 cm let 11 of 24 cube / box grasps slip (the top face seen, its border eroded)


LOCAL_WIDTH = False  # node parameter local_width (training RL_LOCALW)
LW_SLAB_X, LW_Z, LW_GAP, FINGER_OPEN = 0.02, (-0.045, 0.012), 0.01, 0.04


def local_extent(G):
    """env2.local_extent: (lo, hi) across the closing axis of the object piece between the fingers (points in the gripper
    frame), split at gaps > LW_GAP (a cavity, the space between a handle and the body); None if nothing is there."""
    m = (np.abs(G[:, 0]) < LW_SLAB_X) & (G[:, 2] > LW_Z[0]) & (G[:, 2] < LW_Z[1]) & (np.abs(G[:, 1]) < FINGER_OPEN)
    y = np.sort(G[m, 1])
    if len(y) < 5:
        return None
    pieces = np.split(y, np.nonzero(np.diff(y) > LW_GAP)[0] + 1)
    piece = min(pieces, key=lambda q: 0.0 if q[0] <= 0.0 <= q[-1] else min(abs(q[0]), abs(q[-1])))
    if len(piece) < 3:
        return None
    return float(np.percentile(piece, 2)), float(np.percentile(piece, 98))


def grasp_extent(obs, action):
    """What the fingers should close on [m]: the extent across the closing axis of the object piece between the fingers
    (local_extent, not clipped as the opening of grasp_width is), nan if nothing is there."""
    pts = obs[:N_OBJ][obs[:N_OBJ, 3] > 0, :3] / 10.0
    p0, R = grasp_pose(action, np.zeros(3), np.eye(3))
    ext = local_extent((pts - p0) @ R)
    return float(ext[1] - ext[0]) if ext is not None else float('nan')


def grasp_width(obs, action, max_width=0.08):
    """Opening for a grasp: the object's extent (D405 points, 2-98 %) across the closing axis + WIDTH_MARGIN, 3-8 cm
    (training: env2.grasp_width with RL_WIDTH=1); LOCAL_WIDTH: the extent of the piece between the fingers only."""
    pts = obs[:N_OBJ][obs[:N_OBJ, 3] > 0, :3] / 10.0
    p0, R = grasp_pose(action, np.zeros(3), np.eye(3))
    if LOCAL_WIDTH:
        ext = local_extent((pts - p0) @ R)
        if ext is not None:
            return float(np.clip(2 * max(abs(ext[0]), abs(ext[1])) + WIDTH_MARGIN, 0.03, max_width))
    lo, hi = np.percentile(pts @ R[:, 1], [2, 98])
    return float(np.clip(hi - lo + WIDTH_MARGIN, 0.03, max_width))


# ------------------------------------------------------------ multimodal policy + local grasp evaluator (2/11)
# training: .hand_tmp/rl_grasp/mm.py (K proposals, winner-takes-all on search demonstrations) and gq.py (P(held), P(hand
# contact) from the D405 points in the gripper frame of a candidate). Same networks and inputs here.

class MMPolicy(nn.Module):
    def __init__(self, k=12, obs_dim=OBS_DIM, act_dim=ACT_DIM):
        super().__init__()
        self.k, self.act_dim = k, act_dim
        self.enc = nn.Sequential(nn.Conv1d(obs_dim, 64, 1), nn.ReLU(), nn.Conv1d(64, 128, 1), nn.ReLU(), nn.Conv1d(128, 256, 1))
        self.heads = nn.Sequential(nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, k * act_dim))
        self.score = nn.Sequential(nn.Linear(256, 128), nn.ReLU(), nn.Linear(128, k))

    def forward(self, obs):
        h = self.enc(obs.transpose(1, 2)).max(2).values
        return torch.tanh(self.heads(h)).view(-1, self.k, self.act_dim), self.score(h)

    def proposals(self, obs):
        a, s = self(obs)
        order = s.argsort(1, descending=True)
        return torch.gather(a, 1, order[..., None].expand(-1, -1, self.act_dim))


class GQNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.enc = nn.Sequential(nn.Conv1d(4, 64, 1), nn.ReLU(), nn.Conv1d(64, 128, 1), nn.ReLU(), nn.Conv1d(128, 256, 1))
        self.head = nn.Sequential(nn.Linear(256 + 1, 128), nn.ReLU(), nn.Linear(128, 2))

    def forward(self, pts, width):
        h = self.enc(pts.transpose(1, 2)).max(2).values
        return self.head(torch.cat([h, width[:, None]], 1))


GQ_CROP_M, GQ_PTS = 0.12, 256
FP16 = False  # half precision for the evaluator-5 nets (checked against fp32 before use)


def gripper_points(obs, action):
    """The observation in the gripper frame of this grasp, within GQ_CROP_M of the TCP, GQ_PTS points, x10, + flag."""
    P, flag = obs[:, :3] / 10.0, obs[:, 3]
    keep = flag != 0
    P, flag = P[keep], flag[keep]
    p, R = grasp_pose(action, np.zeros(3), np.eye(3))
    G = (P - p) @ R
    near = np.linalg.norm(G, axis=1) < GQ_CROP_M
    G, flag = G[near], flag[near]
    out = np.zeros((GQ_PTS, 4), np.float32)
    if len(G):
        idx = np.random.default_rng(0).choice(len(G), GQ_PTS, replace=len(G) < GQ_PTS)
        out[:, :3], out[:, 3] = G[idx] * 10.0, flag[idx]
    return out


def candidates(props, rng, n=64):
    """The proposals, perturbations of them, uniform ones (gq.candidates)."""
    k = len(props)
    pert = props[rng.integers(0, k, n // 2)] + 0.15 * rng.standard_normal((n // 2, ACT_DIM))
    uni = rng.uniform(-1, 1, (n - k - n // 2, ACT_DIM))
    return np.clip(np.vstack([props, pert, uni]), -1, 1)


# ------------------------------------------------------------ the user's grasps of an object on an upturned palm (2/11)
# straight from above, fingertips PALM_GAP (+2 mm) over the palm; or horizontal with the closing axis horizontal, the TCP the
# finger half-thickness + PALM_GAP (+2 mm) over the palm; any other approach to an upturned palm is not taken
PALM_UP_DEG, PALM_APPROACH_TOL_DEG, PALM_GAP = 35.0, 20.0, 0.005
TIP_PAST_TCP, FINGER_HALF_X, PAD_CENTRE = 0.010, 0.0105, 0.0185


def palm_up(normal):
    return normal is not None and normal[2] / max(np.linalg.norm(normal), 1e-9) > np.cos(np.radians(PALM_UP_DEG))


def palm_approach_ok(R):
    tol = np.sin(np.radians(PALM_APPROACH_TOL_DEG))
    return bool(R[:, 2] @ -Z > np.cos(np.radians(PALM_APPROACH_TOL_DEG)) or
                (abs(R[:, 2] @ Z) < tol and abs(R[:, 1] @ Z) < tol))


def action_of(p, R, cv, A):
    """Inverse of grasp_pose (the symmetric gripper's roll folded into +-90 deg)."""
    off = np.clip(A.T @ (p - cv) / OFFSET_M, -1, 1)
    ap = A.T @ R[:, 2]
    el = np.degrees(np.arcsin(np.clip(-ap[2], -1, 1)))
    az = np.degrees(np.arctan2(ap[1], ap[0]))
    _, R0 = grasp_pose(np.r_[off, az / 90.0, (el - 30.0) / 60.0, 0.0], cv, A)
    roll = np.degrees(np.arctan2(R[:, 1] @ -R0[:, 0], R[:, 1] @ R0[:, 1]))
    roll = (roll + 90.0) % 180.0 - 90.0
    return np.clip(np.r_[off, az / 90.0, (el - 30.0) / 60.0, roll / 90.0], -1, 1)


def palm_candidates(cv, A, palm_z, n_roll=8):
    """The two prescribed grasps as actions (palm_z: height of the palm skin in the base frame)."""
    P, Rs = [], []
    for k in range(n_roll):
        y = A @ np.array([np.cos(np.pi * k / n_roll), np.sin(np.pi * k / n_roll), 0.0])
        Rs.append(np.column_stack([np.cross(y, -Z), y, -Z]))
        P.append(np.array([cv[0], cv[1], palm_z + PALM_GAP + 0.002 + TIP_PAST_TCP]))
    for az in np.radians([-45.0, -22.5, 0.0, 22.5, 45.0]):
        ap = A @ np.array([np.cos(az), np.sin(az), 0.0])
        y = np.cross(Z, ap)
        y /= np.linalg.norm(y)
        p = cv + PAD_CENTRE * ap
        p[2] = palm_z + PALM_GAP + 0.002 + FINGER_HALF_X
        P.append(p)
        Rs.append(np.column_stack([np.cross(y, ap), y, ap]))
    return action_of_batch(P, Rs, cv, A)


# ------------------------------------------------------------ shape-primitive and rim candidates (3/11, training env2)
PRIM_SLICE, PRIM_MAXW = 0.008, 0.076
RIM_BAND, RIM_DEPTH, RIM_MIN_R, RIM_IN = 0.008, 0.015, 0.015, 0.012


def prim_candidates(obs, cv, A, step=0.012, n_max=64):
    """env2.prim_candidates: the visible object cut in slices along its principal axis, a closing axis wherever a slice is
    narrow enough (<= PRIM_MAXW), the pads on the slice centre, approaches across it (both sides, from above, from the robot);
    end to end if the object is short enough."""
    P = cv + (obs[:N_OBJ][obs[:N_OBJ, 3] > 0, :3] / 10.0) @ A.T
    if len(P) < 20:
        return np.zeros((0, ACT_DIM))
    c = P.mean(0)
    e1 = np.linalg.svd(P - c, full_matrices=False)[2][0]
    s = (P - c) @ e1
    acts = []

    poses = []

    def add(centre, y, ap):  # checked all at once below (4/11 night: np.cross per pose was ~3 ms per frame)
        poses.append((centre, y, ap))

    lo, hi = np.percentile(s, [2, 98])
    for s0 in np.arange(lo + PRIM_SLICE, hi - PRIM_SLICE + 1e-9, step):
        sl = P[np.abs(s - s0) < PRIM_SLICE]
        if len(sl) < 8:
            continue
        cs = sl.mean(0)
        Q = sl - cs
        Q = Q - np.outer(Q @ e1, e1)
        u = np.linalg.svd(Q, full_matrices=False)[2][0]
        u = u - (u @ e1) * e1
        u /= max(np.linalg.norm(u), 1e-9)
        for y in (u, np.cross(e1, u)):
            if np.ptp(Q @ y) > PRIM_MAXW:
                continue
            other = np.cross(e1, y)
            for ap in (other, -other, -Z, A[:, 0]):
                add(cs, y, ap)
    if hi - lo <= PRIM_MAXW:
        for ap in (-Z, A[:, 0], np.cross(e1, Z)):
            add(c, e1, ap)
    if poses:
        C, Y, AP = (np.array([q[k] for q in poses], dtype=np.float64) for k in range(3))
        AP = AP - (AP * Y).sum(1, keepdims=True) * Y
        nrm = np.linalg.norm(AP, axis=1)
        keep = nrm >= 0.3
        AP = AP / np.maximum(nrm, 1e-12)[:, None]
        keep &= AP @ Z <= 0.5
        C, Y, AP = C[keep], Y[keep], AP[keep]
        Rs = np.stack([np.cross(Y, AP), Y, AP], 2)
        acts = action_of_batch(C + PAD_CENTRE * AP, Rs, cv, A) if len(C) else np.zeros((0, ACT_DIM))
    else:
        acts = np.zeros((0, ACT_DIM))
    if len(acts) > n_max:
        acts = acts[np.linspace(0, len(acts) - 1, n_max).round().astype(int)]
    return acts


def rim_candidates(obs, cv, A, n=8):
    """env2.rim_candidates: an open container seen from above taken on its wall, one finger inside and one outside."""
    P = cv + (obs[:N_OBJ][obs[:N_OBJ, 3] > 0, :3] / 10.0) @ A.T
    if len(P) < 30:
        return np.zeros((0, ACT_DIM))
    top = P[:, 2].max()
    band = P[P[:, 2] > top - RIM_BAND]
    c = band[:, :2].mean(0)
    r = np.linalg.norm(band[:, :2] - c, axis=1)
    if len(band) < 15 or np.median(r) < RIM_MIN_R:
        return np.zeros((0, ACT_DIM))
    ang = np.arctan2(*(band[:, :2] - c).T[::-1])
    cover = len(np.unique(np.floor((ang + np.pi) / (np.pi / 8))))
    inner = P[np.linalg.norm(P[:, :2] - c, axis=1) < 0.6 * np.median(r)]
    if not ((len(inner) == 0 or np.median(inner[:, 2]) < top - RIM_DEPTH) and cover >= 10 and r.std() < 0.35 * np.median(r)):
        return np.zeros((0, ACT_DIM))
    P, Rs = [], []
    for k in range(n):
        a_ = 2 * np.pi * k / n
        near = band[np.abs(((ang - a_ + np.pi) % (2 * np.pi)) - np.pi) < np.pi / n]
        if not len(near):
            continue
        w = near.mean(0)
        y = np.r_[np.cos(a_), np.sin(a_), 0.0]
        P.append(np.array([w[0], w[1], top - RIM_IN]))
        Rs.append(np.column_stack([np.cross(y, -Z), y, -Z]))
    return action_of_batch(P, Rs, cv, A) if P else np.zeros((0, ACT_DIM))


# ------------------------------------------------------------ rim and palm candidates v2 (10/11, full-sim dumps studied in env2)
# cup, 102 frames: the rim candidates above came out in 10 % of the frames (the ring must be seen over 225 deg) and the palm-side
# rule rejected all of them (a top-down approach is 90 deg from the normal of the hand on the handle); with the circle fitted
# to the seen arc they come out in 92 % of the frames at 0.30-0.45 m and hold 0.91 (node parameter palm_top_deg lets them pass).
RIM_MAX_R = 0.09
RIM_INS = (0.012, 0.025)
RIM_COVER = 5  # of 16 sectors of the fitted circle with band points (112 deg of rim)


def fit_circle(xy):
    """Algebraic (Kasa) circle fit, two passes without the points farther than 6 mm from the first circle."""
    def kasa(q):
        Aq = np.c_[2 * q, np.ones(len(q))]
        sol = np.linalg.lstsq(Aq, (q ** 2).sum(1), rcond=None)[0]
        c = sol[:2]
        return c, float(np.sqrt(max(sol[2] + c @ c, 1e-12)))
    c, r = kasa(xy)
    keep = np.abs(np.linalg.norm(xy - c, axis=1) - r) < 0.006
    if keep.sum() >= 10:
        c, r = kasa(xy[keep])
    return c, r


def rim_poses(P, n=8, depths=RIM_INS, cover_min=RIM_COVER):
    """P: object points (base frame). List of (p, R) with R columns x, y closing (radial), z approach (-Z)."""
    if len(P) < 30:
        return []
    top = P[:, 2].max()
    band = P[P[:, 2] > top - RIM_BAND]
    if len(band) < 15:
        return []
    c, r0 = fit_circle(band[:, :2])
    d = np.linalg.norm(band[:, :2] - c, axis=1)
    res = np.abs(d - r0)
    if not (RIM_MIN_R <= r0 <= RIM_MAX_R) or np.mean(res < 0.006) < 0.8:
        return []
    ang = np.arctan2(*(band[:, :2] - c).T[::-1])
    cover = len(np.unique(np.floor((ang + np.pi) / (np.pi / 8))))
    inner = P[np.linalg.norm(P[:, :2] - c, axis=1) < 0.6 * r0]
    if not ((len(inner) == 0 or np.median(inner[:, 2]) < top - RIM_DEPTH) and cover >= cover_min):
        return []
    out = []
    for k in range(n):
        a_ = 2 * np.pi * k / n
        if not (np.abs(((ang - a_ + np.pi) % (2 * np.pi)) - np.pi) < np.pi / n).any():
            continue
        y = np.r_[np.cos(a_), np.sin(a_), 0.0]
        R = np.column_stack([np.cross(y, -Z), y, -Z])
        for dz in depths:
            out.append((np.r_[c + r0 * y[:2], top - dz], R))
    return out


# ------------------------------------------------------------ objects resting on an upturned palm, v2 (10/11)
# study of the dumps (study_x1): on the mouse the held grasps close along its width from above, 59 % of the tested candidates
# touched the hand (TCP at the object's mid height: the tips in the palm). The 8 rolls over the centroid at one height become:
# closing along the visible object's narrow horizontal axis (+-20 deg), at the centroid and along the long axis, the tips at
# several heights over the palm, never higher than PALM2_GRIP under the object's top.
PALM2_GAPS = (0.007, 0.012, 0.018)
PALM2_GRIP = 0.015  # pads at least this far under the object's top
PALM2_BODY = 0.040  # the fingers are 4.5 cm long behind the TCP: the TCP at most this far under the object's top
PALM2_STEPS = (-0.03, -0.015, 0.0, 0.015, 0.03)


def palm2_poses(P, palm_z, tip, max_w=0.078):
    """P: object points (base frame); palm_z: palm skin height; tip: fingertips past the TCP. List of (p, R)."""
    if len(P) < 20:
        return []
    c = P.mean(0)
    Q = P[:, :2] - c[:2]
    e = np.linalg.svd(Q, full_matrices=False)[2]
    long_, short = e[0], e[1]
    top = np.percentile(P[:, 2], 98)
    out = []
    for s in PALM2_STEPS:
        sl = Q[np.abs(Q @ long_ - s) < 0.008]
        if len(sl) < 5:
            continue
        mid = 0.5 * (np.percentile(sl @ short, 2) + np.percentile(sl @ short, 98))
        if np.ptp(sl @ short) > max_w:
            continue
        xy = c[:2] + s * long_ + mid * short
        for deg in (0.0, -20.0, 20.0):
            a = np.radians(deg)
            y2 = np.cos(a) * short + np.sin(a) * long_
            y = np.r_[y2, 0.0]
            R = np.column_stack([np.cross(y, -Z), y, -Z])
            seen = []
            for gap in PALM2_GAPS:
                # the gripper's body (PALM2_BODY behind the TCP) stays over the object's top: on a tall object (bottle, can) the
                # pads take its upper part (c1_s0, 10/11: the TCP 2 cm over the palm of a 20 cm bottle, the body on its top, stuck)
                z_tcp = max(palm_z + gap + tip, top - PALM2_BODY)
                if (z_tcp - tip > top - PALM2_GRIP and gap != PALM2_GAPS[0]) or any(abs(z_tcp - q) < 0.003 for q in seen):
                    continue
                seen.append(z_tcp)
                out.append((np.r_[xy, z_tcp], R))
    if np.ptp(Q @ long_) <= max_w:  # short enough: also along its length, over the centroid
        y = np.r_[long_, 0.0]
        R = np.column_stack([np.cross(y, -Z), y, -Z])
        for gap in PALM2_GAPS[:1 if palm_z + PALM2_GAPS[0] + tip < top - PALM2_BODY else 2]:
            out.append((np.r_[c[:2], max(palm_z + gap + tip, top - PALM2_BODY)], R))
    return out


# ------------------------------------------------------------ thin walls, any shape (10/11 evening)
# The user: "an object with a hole can be taken in the hollow, one finger in and one out, as the cup". The rim circle above needs
# a circle; here any thin wall at the top of the visible object: a line-like patch of the top band, thin across it, with free
# space on both sides down to the pad depth (tape ring, bowl, jar, box without lid, a plate held on edge). Never-seen objects of
# the full sim (u2_s0 / u3_s0): tape 3/6, bowl 5/6, jar 4/6 with a grasp across the whole object or none.
WALL_BAND, WALL_T_MAX, WALL_NEAR, WALL_GAP, WALL_FREE = 0.008, 0.022, 0.014, 0.010, 0.006
WALL_INS = (0.012, 0.022)


def wall_poses(P, n_max=10, depths=WALL_INS):
    """P: object points (base frame). List of (p, R), R columns x, y closing (across the wall), z approach (-Z)."""
    if len(P) < 40:
        return []
    top = np.percentile(P[:, 2], 99.5)
    band = P[P[:, 2] > top - WALL_BAND]
    if len(band) < 20:
        return []
    _, idx = np.unique(np.floor(band[:, :2] / 0.015).astype(int), axis=0, return_index=True)
    found = []
    for b in band[idx]:
        nb = band[np.linalg.norm(band[:, :2] - b[:2], axis=1) < WALL_NEAR][:, :2]
        if len(nb) < 6:
            continue
        ctr = nb.mean(0)
        _, sv, vt = np.linalg.svd(nb - ctr, full_matrices=False)
        if sv[1] > 0.6 * sv[0]:  # a patch of a flat top face, not a wall seen from above
            continue
        nrm = vt[1]
        t = float(np.ptp((nb - ctr) @ nrm))
        if t > WALL_T_MAX:
            continue
        free = []
        for dz in depths:  # both fingers' way down beside the wall free of object points
            ok = True
            for sgn in (-1.0, 1.0):
                f = ctr + sgn * (0.5 * t + WALL_GAP) * nrm
                near = P[np.linalg.norm(P[:, :2] - f, axis=1) < WALL_FREE]
                if len(near) and near[:, 2].max() > top - dz - 0.003:
                    ok = False
                    break
            if ok:
                free.append(dz)
        if not free:
            continue
        y = np.r_[nrm, 0.0]
        R = np.column_stack([np.cross(y, -Z), y, -Z])
        found.append([(np.r_[ctr, top - dz], R) for dz in free])
    if len(found) > n_max:
        found = [found[i] for i in np.linspace(0, len(found) - 1, n_max).round().astype(int)]
    return [q for f in found for q in f]


def _obj_points(obs, cv, A):
    return cv + (obs[:N_OBJ][obs[:N_OBJ, 3] > 0, :3] / 10.0) @ A.T


def rim_candidates2(obs, cv, A, n=8):
    poses = rim_poses(_obj_points(obs, cv, A), n)
    return action_of_batch([p for p, _ in poses], [R for _, R in poses], cv, A) if poses else np.zeros((0, ACT_DIM))


def wall_candidates(obs, cv, A):
    poses = wall_poses(_obj_points(obs, cv, A))
    return action_of_batch([p for p, _ in poses], [R for _, R in poses], cv, A) if poses else np.zeros((0, ACT_DIM))


def palm_candidates2(obs, cv, A, palm_z):
    poses = palm2_poses(_obj_points(obs, cv, A), palm_z, TIP_PAST_TCP)
    return action_of_batch([p for p, _ in poses], [R for _, R in poses], cv, A) if poses else np.zeros((0, ACT_DIM))


# ------------------------------------------------------------ the evaluator's inputs for all candidates at once, on the GPU
# (3/11, the user: everything real time. One candidate at a time in numpy: ~25 ms for the openings and the gripper-frame points
# of 74 candidates, x3 with the CEM refinement, and the pose node publishing 300-450 ms after the frame)
def grasp_poses_local(acts):
    """grasp_pose(a, 0, I) for N actions at once (the observation frame): (N x 3, N x 3 x 3)."""
    a = np.clip(np.asarray(acts, dtype=np.float64), -1.0, 1.0)
    p = OFFSET_M * a[:, :3]
    az, el, roll = np.radians(90.0 * a[:, 3]), np.radians(30.0 + 60.0 * a[:, 4]), np.radians(90.0 * a[:, 5])
    ap = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el)], 1)
    ref = np.where((np.abs(ap @ Z) < 0.95)[:, None], Z[None], np.array([0.0, 1.0, 0.0])[None])
    y0 = np.cross(ap, ref)
    y0 /= np.linalg.norm(y0, axis=1, keepdims=True)
    y = np.cos(roll)[:, None] * y0 + np.sin(roll)[:, None] * np.cross(ap, y0)
    return p, np.stack([np.cross(y, ap), y, ap], 2)


def score_batch(obs, acts, gq, dev, max_width=0.08, n_pts=GQ_PTS):
    """(widths (N,), quality (N,)) of N actions: the same inputs as grasp_width (LOCAL_WIDTH: the piece between the fingers,
    min-max instead of the 2-98 % percentiles) and gripper_points (random points of the crop, repeated when fewer), batched."""
    import torch
    acts = np.asarray(acts)
    pn, Rn = grasp_poses_local(acts)
    p = torch.as_tensor(pn, dtype=torch.float32, device=dev)                                         # N x 3
    R = torch.as_tensor(Rn, dtype=torch.float32, device=dev)                                         # N x 3 x 3
    O = torch.as_tensor(obs, dtype=torch.float32, device=dev)
    keep = O[:, 3] != 0
    P, flag = O[keep, :3] / 10.0, O[keep, 3]
    G = torch.einsum('nmk,nkj->nmj', P[None] - p[:, None], R)                                         # N x M x 3
    obj = (flag > 0)[None].expand(len(acts), -1)
    # opening
    y = G[..., 1]
    glo = torch.where(obj, y, torch.full_like(y, 1e9)).min(1).values
    ghi = torch.where(obj, y, torch.full_like(y, -1e9)).max(1).values
    width = (ghi - glo + WIDTH_MARGIN)
    if LOCAL_WIDTH:
        slab = obj & (G[..., 0].abs() < LW_SLAB_X) & (G[..., 2] > LW_Z[0]) & (G[..., 2] < LW_Z[1]) & (y.abs() < FINGER_OPEN)
        ys, order = torch.sort(torch.where(slab, y, torch.full_like(y, 1e3)), 1)
        valid = ys < 1e2
        gap = torch.zeros_like(ys, dtype=torch.long)
        gap[:, 1:] = ((ys[:, 1:] - ys[:, :-1]) > LW_GAP).long()
        piece = gap.cumsum(1)
        near = torch.where(valid, ys.abs(), torch.full_like(ys, 1e9)).argmin(1)
        inp = valid & (piece == piece.gather(1, near[:, None]))
        lo = torch.where(inp, ys, torch.full_like(ys, 1e9)).min(1).values
        hi = torch.where(inp, ys, torch.full_like(ys, -1e9)).max(1).values
        okp = (valid.sum(1) >= 5) & (inp.sum(1) >= 3)
        width = torch.where(okp, 2 * torch.maximum(lo.abs(), hi.abs()) + WIDTH_MARGIN, width)
    width = width.clamp(0.03, max_width)
    # gripper-frame points within the crop, n_pts of them (random order, repeated when fewer)
    near = G.norm(dim=2) < GQ_CROP_M
    keys = torch.where(near, torch.rand(near.shape, device=dev), torch.full(near.shape, -1.0, device=dev))
    order = keys.argsort(1, descending=True)
    k = near.sum(1).clamp(min=1)
    pick = order.gather(1, (torch.arange(n_pts, device=dev)[None] % k[:, None]))
    pts = torch.cat([G.gather(1, pick[..., None].expand(-1, -1, 3)) * 10.0,
                     flag[None].expand(len(acts), -1).gather(1, pick)[..., None]], 2)
    pts = torch.where((near.sum(1) > 0)[:, None, None], pts, torch.zeros_like(pts))
    with torch.no_grad():
        pr = torch.sigmoid(gq(pts, width))
    return width.cpu().numpy(), (pr[:, 0] * (1 - pr[:, 1])).cpu().numpy()


# ------------------------------------------------------------ evaluator 5 (training .hand_tmp/rl_grasp/gq5.py), batched on the GPU
class GQ5Net(nn.Module):
    def __init__(self, n_feat=21):
        super().__init__()
        self.enc = nn.Sequential(nn.Conv1d(4, 64, 1), nn.ReLU(), nn.Conv1d(64, 128, 1), nn.ReLU(), nn.Conv1d(128, 256, 1))
        self.fenc = nn.Sequential(nn.Linear(n_feat, 64), nn.ReLU(), nn.Linear(64, 64), nn.ReLU())
        self.head = nn.Sequential(nn.Linear(256 + 64 + 1, 192), nn.ReLU(), nn.Linear(192, 64), nn.ReLU(), nn.Linear(64, 2))

    def forward(self, pts, width, feat):
        h = self.enc(pts.transpose(1, 2)).max(2).values
        return self.head(torch.cat([h, self.fenc(feat), width[:, None]], 1))


def _box_dist_t(Q, c, half):
    q = (Q - c).abs() - half
    return q.clamp(min=0).norm(dim=-1) + q.max(-1).values.clamp(max=0)


CW = 1.0   # 9/12: the contact weight of score_batch5 (methods.py cw=<alpha>)


@torch.inference_mode()
def score_batch5(obs, acts, nets, dev, max_width=0.08, palm_rel=None, n_rel=None, n_pts=GQ_PTS, feats=False):
    """(widths, quality) with the evaluator-5 ensemble: score_batch's openings and points + gq5.features, all candidates at
    once (local extent min-max instead of the 2-98 % percentiles)."""
    acts = np.asarray(acts)
    pn, Rn = grasp_poses_local(acts)
    p = torch.as_tensor(pn, dtype=torch.float32, device=dev)
    R = torch.as_tensor(Rn, dtype=torch.float32, device=dev)
    O = torch.as_tensor(obs, dtype=torch.float32, device=dev)
    keep = O[:, 3] != 0
    P, flag = O[keep, :3] / 10.0, O[keep, 3]
    N = len(acts)
    G = torch.einsum('nmk,nkj->nmj', P[None] - p[:, None], R)
    obj = (flag > 0)[None].expand(N, -1)
    ctx = (flag < 0)[None].expand(N, -1)
    y = G[..., 1]
    big = torch.full_like(y, 1e9)
    glo, ghi = torch.where(obj, y, big).min(1).values, torch.where(obj, y, -big).max(1).values
    width = ghi - glo + WIDTH_MARGIN
    slab = obj & (G[..., 0].abs() < LW_SLAB_X) & (G[..., 2] > LW_Z[0]) & (G[..., 2] < LW_Z[1]) & (y.abs() < FINGER_OPEN)
    ys, _ = torch.sort(torch.where(slab, y, torch.full_like(y, 1e3)), 1)
    valid = ys < 1e2
    gap = torch.zeros_like(ys, dtype=torch.long)
    gap[:, 1:] = ((ys[:, 1:] - ys[:, :-1]) > LW_GAP).long()
    piece = gap.cumsum(1)
    nearest = torch.where(valid, ys.abs(), torch.full_like(ys, 1e9)).argmin(1)
    inp = valid & (piece == piece.gather(1, nearest[:, None]))
    # 2 and 98 % percentiles of the piece (linear interpolation, as np.percentile in env2.local_extent): the piece is a
    # contiguous run of the sorted values (4/11: min-max instead moved the evaluator-5c scores, correlation 0.66)
    cnt = inp.sum(1)
    first = torch.where(inp, torch.arange(ys.shape[1], device=dev)[None].expand_as(ys), torch.full_like(ys, 10 ** 6, dtype=torch.long)).min(1).values
    def pct(q):
        pos = first.float() + q * (cnt - 1).clamp(min=0).float()
        i0 = pos.floor().long().clamp(0, ys.shape[1] - 1)
        i1 = (i0 + 1).clamp(max=ys.shape[1] - 1)
        fr = pos - pos.floor()
        v0, v1 = ys.gather(1, i0[:, None])[:, 0], ys.gather(1, i1[:, None])[:, 0]
        return torch.where(fr > 0, v0 + fr * (v1 - v0), v0)
    lo, hi = pct(0.02), pct(0.98)
    okp = (valid.sum(1) >= 5) & (cnt >= 3)
    if LOCAL_WIDTH:
        width = torch.where(okp, 2 * torch.maximum(lo.abs(), hi.abs()) + WIDTH_MARGIN, width)
    width = width.clamp(0.03, max_width)
    # features (gq5.features)
    f = torch.zeros(N, 21, device=dev)
    f[:, 0] = width / 0.08
    pad = obj & (G[..., 0].abs() < 0.0155) & (y.abs() < width[:, None] / 2) & (G[..., 2] > -0.045) & (G[..., 2] < 0.01)
    npad = pad.sum(1).float()
    f[:, 1] = (npad / 50.0).clamp(max=3.0)
    mean_pad = (G * pad[..., None]).sum(1) / npad.clamp(min=1)[:, None]
    f[:, 2:5] = torch.where(npad[:, None] > 0, (mean_pad / 0.02).clamp(-3, 3), torch.zeros_like(mean_pad))
    f[:, 5] = torch.where(okp, lo / 0.04, torch.zeros_like(lo))
    f[:, 6] = torch.where(okp, hi / 0.04, torch.zeros_like(hi))
    f[:, 7] = okp.float()
    if bool(ctx.any()):
        half_f = torch.tensor([0.0105, 0.0095, 0.0275], device=dev)
        cf = torch.zeros(N, 1, 3, device=dev)
        cf[:, 0, 1] = width / 2 + 0.0095
        cf[:, 0, 2] = -0.0175
        cf2 = cf.clone()
        cf2[:, 0, 1] = -cf[:, 0, 1]
        df = torch.minimum(_box_dist_t(G, cf, half_f), _box_dist_t(G, cf2, half_f))
        db = _box_dist_t(G, torch.tensor([0.0, 0.0, -0.0725], device=dev), torch.tensor([0.03, 0.10, 0.0275], device=dev))
        inf = torch.full_like(df, 1e9)
        f[:, 8] = (torch.where(ctx, df, inf).min(1).values / 0.05).clamp(-1, 2)
        f[:, 9] = (torch.where(ctx, db, inf).min(1).values / 0.05).clamp(-1, 2)
        f[:, 10] = ((ctx & (df < 0.01)).sum(1).float() / 20.0).clamp(max=3.0)
        f[:, 11] = ((ctx & (df < 0.025)).sum(1).float() / 20.0).clamp(max=3.0)
    else:
        f[:, 8] = f[:, 9] = 2.0
    ap, yv = R[:, :, 2], R[:, :, 1]
    f[:, 12], f[:, 13], f[:, 14] = -ap[:, 2], ap[:, 0], yv[:, 2].abs()
    if palm_rel is not None:
        n = torch.as_tensor(n_rel / max(np.linalg.norm(n_rel), 1e-9), dtype=torch.float32, device=dev)
        pr = torch.as_tensor(palm_rel, dtype=torch.float32, device=dev)
        f[:, 15] = (((p - pr) @ n) / 0.05).clamp(-2, 4)
        f[:, 16] = -(ap @ n)
        f[:, 17] = 1.0
        tips = torch.stack([p + s * (width / 2)[:, None] * yv for s in (-1.0, 1.0)], 1)
        f[:, 18] = (((tips - pr) @ n).min(1).values / 0.05).clamp(-2, 4)
    # as trained (gq5.features: ptp of the gripper-frame object points projected on the closing axis expressed in frame A)
    proj = (G * yv[:, None, :]).sum(-1)
    pb = torch.full_like(proj, 1e9)
    f[:, 19] = ((torch.where(obj, proj, -pb).max(1).values - torch.where(obj, proj, pb).min(1).values).clamp(min=0) / 0.08).clamp(0, 3)
    f[:, 20] = (p[:, :2].norm(dim=1) / 0.05).clamp(0, 4)
    # points (score_batch)
    near = G.norm(dim=2) < GQ_CROP_M
    keys = torch.where(near, torch.rand(near.shape, device=dev), torch.full(near.shape, -1.0, device=dev))
    order = keys.argsort(1, descending=True)
    k = near.sum(1).clamp(min=1)
    pick = order.gather(1, (torch.arange(n_pts, device=dev)[None] % k[:, None]))
    pts = torch.cat([G.gather(1, pick[..., None].expand(-1, -1, 3)) * 10.0, flag[None].expand(N, -1).gather(1, pick)[..., None]], 2)
    pts = torch.where((near.sum(1) > 0)[:, None, None], pts, torch.zeros_like(pts))
    if hasattr(nets, 'ctx'):  # a TensorRT engine of the whole ensemble (handover_grasp.TrtNet, gq5.onnx): q directly
        q = nets(pts, width, f)[0]
    else:
        with torch.autocast('cuda', dtype=torch.float16, enabled=FP16 and str(dev).startswith('cuda')):  # 4/11: real time
            # 9/12/2026 (the user: contacts ~3 % with ~8 % new offers): CW = alpha in P(held) x (1 - P(contact))^alpha; 1 = as trained
            q = torch.stack([torch.sigmoid(lg[:, 0].float()) * torch.sigmoid(-lg[:, 1].float()) ** CW
                             for lg in (net(pts, width, f) for net in nets)]).mean(0)
    wq = torch.stack([width, q]).cpu().numpy()  # one transfer
    return (wq[0], wq[1], f.cpu().numpy()) if feats else (wq[0], wq[1])



_CONSTS = {}


def _consts(dev):
    """Finger and gripper-body boxes on the device, made once (no host copies inside a CUDA graph capture)."""
    key = str(dev)
    if key not in _CONSTS:
        _CONSTS[key] = (torch.tensor([0.0105, 0.0095, 0.0275], device=dev), torch.tensor([0.0, 0.0, -0.0725], device=dev),
                        torch.tensor([0.03, 0.10, 0.0275], device=dev))
    return _CONSTS[key]


def _score5_core(p, R, O, pr, nv, nets, max_width, n_pts):
    """score_batch5 without host synchronisation and with fixed shapes (4/11 night, CUDA graph): the policy cloud O keeps
    its zero-flag padding (out of both object and context), the context features are computed even without context
    (same values: no context gives the clamp ceiling 2 and zero counts), the palm terms always. Returns (width, q, f)."""
    dev = O.device
    P, flag = O[:, :3] / 10.0, O[:, 3]
    N = p.shape[0]
    G = torch.einsum('nmk,nkj->nmj', P[None] - p[:, None], R)
    obj = (flag > 0)[None].expand(N, -1)
    ctx = (flag < 0)[None].expand(N, -1)
    y = G[..., 1]
    big = torch.full_like(y, 1e9)
    glo, ghi = torch.where(obj, y, big).min(1).values, torch.where(obj, y, -big).max(1).values
    width = ghi - glo + WIDTH_MARGIN
    slab = obj & (G[..., 0].abs() < LW_SLAB_X) & (G[..., 2] > LW_Z[0]) & (G[..., 2] < LW_Z[1]) & (y.abs() < FINGER_OPEN)
    ys, _ = torch.sort(torch.where(slab, y, torch.full_like(y, 1e3)), 1)
    valid = ys < 1e2
    gap = torch.zeros_like(ys, dtype=torch.long)
    gap[:, 1:] = ((ys[:, 1:] - ys[:, :-1]) > LW_GAP).long()
    piece = gap.cumsum(1)
    nearest = torch.where(valid, ys.abs(), torch.full_like(ys, 1e9)).argmin(1)
    inp = valid & (piece == piece.gather(1, nearest[:, None]))
    cnt = inp.sum(1)
    first = torch.where(inp, torch.arange(ys.shape[1], device=dev)[None].expand_as(ys),
                        torch.full_like(ys, 10 ** 6, dtype=torch.long)).min(1).values

    def pct(q):
        pos = first.float() + q * (cnt - 1).clamp(min=0).float()
        i0 = pos.floor().long().clamp(0, ys.shape[1] - 1)
        i1 = (i0 + 1).clamp(max=ys.shape[1] - 1)
        fr = pos - pos.floor()
        v0, v1 = ys.gather(1, i0[:, None])[:, 0], ys.gather(1, i1[:, None])[:, 0]
        return torch.where(fr > 0, v0 + fr * (v1 - v0), v0)
    lo, hi = pct(0.02), pct(0.98)
    okp = (valid.sum(1) >= 5) & (cnt >= 3)
    if LOCAL_WIDTH:
        width = torch.where(okp, 2 * torch.maximum(lo.abs(), hi.abs()) + WIDTH_MARGIN, width)
    width = width.clamp(0.03, max_width)
    f = torch.zeros(N, 21, device=dev)
    f[:, 0] = width / 0.08
    pad = obj & (G[..., 0].abs() < 0.0155) & (y.abs() < width[:, None] / 2) & (G[..., 2] > -0.045) & (G[..., 2] < 0.01)
    npad = pad.sum(1).float()
    f[:, 1] = (npad / 50.0).clamp(max=3.0)
    mean_pad = (G * pad[..., None]).sum(1) / npad.clamp(min=1)[:, None]
    f[:, 2:5] = torch.where(npad[:, None] > 0, (mean_pad / 0.02).clamp(-3, 3), torch.zeros_like(mean_pad))
    f[:, 5] = torch.where(okp, lo / 0.04, torch.zeros_like(lo))
    f[:, 6] = torch.where(okp, hi / 0.04, torch.zeros_like(hi))
    f[:, 7] = okp.float()
    half_f, c_body, h_body = _consts(dev)
    cf = torch.zeros(N, 1, 3, device=dev)
    cf[:, 0, 1] = width / 2 + 0.0095
    cf[:, 0, 2] = -0.0175
    cf2 = cf.clone()
    cf2[:, 0, 1] = -cf[:, 0, 1]
    df = torch.minimum(_box_dist_t(G, cf, half_f), _box_dist_t(G, cf2, half_f))
    db = _box_dist_t(G, c_body, h_body)
    inf = torch.full_like(df, 1e9)
    f[:, 8] = (torch.where(ctx, df, inf).min(1).values / 0.05).clamp(-1, 2)
    f[:, 9] = (torch.where(ctx, db, inf).min(1).values / 0.05).clamp(-1, 2)
    f[:, 10] = ((ctx & (df < 0.01)).sum(1).float() / 20.0).clamp(max=3.0)
    f[:, 11] = ((ctx & (df < 0.025)).sum(1).float() / 20.0).clamp(max=3.0)
    ap, yv = R[:, :, 2], R[:, :, 1]
    f[:, 12], f[:, 13], f[:, 14] = -ap[:, 2], ap[:, 0], yv[:, 2].abs()
    f[:, 15] = (((p - pr) @ nv) / 0.05).clamp(-2, 4)
    f[:, 16] = -(ap @ nv)
    f[:, 17] = 1.0
    tips = torch.stack([p + s * (width / 2)[:, None] * yv for s in (-1.0, 1.0)], 1)
    f[:, 18] = (((tips - pr) @ nv).min(1).values / 0.05).clamp(-2, 4)
    proj = (G * yv[:, None, :]).sum(-1)
    pb = torch.full_like(proj, 1e9)
    f[:, 19] = ((torch.where(obj, proj, -pb).max(1).values - torch.where(obj, proj, pb).min(1).values).clamp(min=0) / 0.08).clamp(0, 3)
    f[:, 20] = (p[:, :2].norm(dim=1) / 0.05).clamp(0, 4)
    near = (G.norm(dim=2) < GQ_CROP_M) & (flag != 0)[None]
    keys = torch.where(near, torch.rand(near.shape, device=dev), torch.full(near.shape, -1.0, device=dev))
    order = keys.argsort(1, descending=True)
    k = near.sum(1).clamp(min=1)
    pick = order.gather(1, (torch.arange(n_pts, device=dev)[None] % k[:, None]))
    pts = torch.cat([G.gather(1, pick[..., None].expand(-1, -1, 3)) * 10.0, flag[None].expand(N, -1).gather(1, pick)[..., None]], 2)
    pts = torch.where((near.sum(1) > 0)[:, None, None], pts, torch.zeros_like(pts))
    if hasattr(nets, 'ctx'):
        q = nets(pts, width, f)[0]
    else:
        with torch.autocast('cuda', dtype=torch.float16, enabled=FP16):
            # 9/12/2026 (the user: contacts ~3 % with ~8 % new offers): CW = alpha in P(held) x (1 - P(contact))^alpha; 1 = as trained
            q = torch.stack([torch.sigmoid(lg[:, 0].float()) * torch.sigmoid(-lg[:, 1].float()) ** CW
                             for lg in (net(pts, width, f) for net in nets)]).mean(0)
    return width, q.reshape(-1).float(), f


class GraphScorer:
    """score_batch5 replayed as CUDA graphs (4/11 night, real time): one GPU submission per call instead of ~200 small
    kernels, which wait behind the tracker's and the detector's work on a shared GPU (7 ms per call under the bag load,
    23-26 ms for candidates + CEM in the node). Candidates are padded to a bucket size; one graph per (bucket, cloud size).
    Falls back to score_batch5 when the palm is unknown or a capture fails."""

    def __init__(self, nets, dev, max_width=0.08, n_pts=GQ_PTS, buckets=(32, 64, 128, 192, 256)):
        self.nets, self.dev, self.max_width, self.n_pts, self.buckets = nets, dev, max_width, n_pts, buckets
        self.graphs, self.failed, self.error = {}, False, None

    @torch.inference_mode(False)
    def _capture(self, B, M):
        with torch.no_grad():
            s = {'p': torch.zeros(B, 3, device=self.dev), 'R': torch.eye(3, device=self.dev).repeat(B, 1, 1),
                 'O': torch.zeros(M, 4, device=self.dev), 'pr': torch.zeros(3, device=self.dev),
                 'nv': torch.tensor([0.0, 0.0, 1.0], device=self.dev)}
            s['O'][:, 3] = 1.0
            s['O'][:, :3] = torch.randn(M, 3, device=self.dev) * 0.3
            run = lambda: _score5_core(s['p'], s['R'], s['O'], s['pr'], s['nv'], self.nets, self.max_width, self.n_pts)
            _consts(self.dev)
            side = torch.cuda.Stream()
            side.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(side):
                for _ in range(3):
                    run()
            torch.cuda.current_stream().wait_stream(side)
            g = torch.cuda.CUDAGraph()
            with torch.cuda.graph(g, stream=side):
                out = run()
        return g, s, out

    def __call__(self, obs, acts, palm_rel=None, n_rel=None):
        acts = np.asarray(acts)
        N = len(acts)
        B = next((b for b in self.buckets if b >= N), None)
        if self.failed or palm_rel is None or B is None or not str(self.dev).startswith('cuda'):
            return score_batch5(obs, acts, self.nets, self.dev, self.max_width, palm_rel, n_rel, self.n_pts)
        key = (B, len(obs))
        if key not in self.graphs:
            try:
                self.graphs[key] = self._capture(B, len(obs))
            except Exception as exc:  # noqa: BLE001
                self.failed, self.error = True, repr(exc)
                return score_batch5(obs, acts, self.nets, self.dev, self.max_width, palm_rel, n_rel, self.n_pts)
        g, s, out = self.graphs[key]
        pn, Rn = grasp_poses_local(np.concatenate([acts, np.repeat(acts[-1:], B - N, 0)]) if B > N else acts)
        nv = np.asarray(n_rel, np.float64)
        with torch.no_grad():
            s['p'].copy_(torch.as_tensor(pn, dtype=torch.float32))
            s['R'].copy_(torch.as_tensor(Rn, dtype=torch.float32))
            s['O'].copy_(torch.as_tensor(np.asarray(obs), dtype=torch.float32))
            s['pr'].copy_(torch.as_tensor(palm_rel, dtype=torch.float32))
            s['nv'].copy_(torch.as_tensor(nv / max(np.linalg.norm(nv), 1e-9), dtype=torch.float32))
            g.replay()
            wq = torch.stack([out[0], out[1]])[:, :N].cpu().numpy()
        return wq[0], wq[1]


def grasp_poses(acts, cv, A):
    """grasp_pose for N actions at once (frame A has z up, so R = A R_local): (N x 3, N x 3 x 3)."""
    pl, Rl = grasp_poses_local(acts)
    return cv + pl @ A.T, np.einsum('ij,njk->nik', A, Rl)


def palm_approach_ok_batch(R):
    tol = np.sin(np.radians(PALM_APPROACH_TOL_DEG))
    down = R[:, :, 2] @ -Z > np.cos(np.radians(PALM_APPROACH_TOL_DEG))
    flat = (np.abs(R[:, :, 2] @ Z) < tol) & (np.abs(R[:, :, 1] @ Z) < tol)
    return down | flat


def grasp_tiers(P, palm_z, R, up, canon_deg=20.0, stand_h=0.08, stand_ratio=1.2, a1_deg=30.0):
    """11/12/2026, the user's rule from the 3D labels (38 scenes) and the twin videos: grasps are simple, from above and from the
    side are the defaults, oblique only if none is found; which goes first depends on how the object sits on the hand (a can
    STANDING on the palm: from the side; the same can LYING on it: from above), i.e. its height against its width / length.
      standing  its top >= stand_h over the palm (palm up) and >= stand_ratio x its horizontal long side, its horizontal short side
                within the open gripper (7.6 cm): tier 0 = from the side (approach within canon_deg of the horizontal),
                tier 1 = from above
      otherwise tier 0 = A1, from above with the fingers on the two short sides (closing axis within a1_deg of the object's
                horizontal minor axis), tier 1 = the other canonical ones
    from above = approach within canon_deg of the vertical, downwards (it may lean towards the robot: the FR3 often reaches a
    high offer from above only leaning 10-15 deg, the pregrasp straight above being out of reach); tier 2 = oblique.
    P the object points (base frame), R (n, 3, 3) the grasps. -> (tiers (n,), standing, (h, short, long))"""
    R = np.asarray(R, dtype=np.float64).reshape(-1, 3, 3)
    apz = R[:, :, 2] @ Z
    cd = np.radians(canon_deg)
    top = -apz >= np.cos(cd)
    side = np.abs(apz) <= np.sin(cd)
    tiers = np.full(len(R), 2, dtype=np.int64)
    if len(P) < 20:
        tiers[top | side] = 1
        return tiers, False, (0.0, 0.0, 0.0)
    P = np.asarray(P, dtype=np.float64)
    # robust (11/12 evening, T41: the standing can read 8.8-10.6 cm wide and 7 cm tall from the D405, the mask's bleed onto the
    # fingers): the sides from the points >= 1.5 cm over the palm (palm up; the fingers are lower), 5-95 % percentiles
    Q = P[P[:, 2] >= palm_z + 0.015] if up else P
    if len(Q) < 20:
        Q = P
    xy = Q[:, :2] - Q[:, :2].mean(0)
    w, v = np.linalg.eigh(xy.T @ xy)
    minor = np.r_[v[:, 0], 0.0]
    pr = lambda x: float(np.percentile(x, 95) - np.percentile(x, 5))
    ws, wl = pr(xy @ v[:, 0]), pr(xy @ v[:, 1])
    h = float(np.percentile(P[:, 2], 98) - palm_z) if up else pr(P[:, 2])
    standing = bool(h >= stand_h and h >= stand_ratio * wl and ws <= FINGER_OPEN * 2.0 - 0.004)
    if standing:
        tiers[side] = 0
        tiers[top & ~side] = 1
    else:
        a1 = top & (np.abs(R[:, :, 1] @ minor) >= np.cos(np.radians(a1_deg)))
        tiers[a1] = 0
        tiers[(top | side) & ~a1] = 1
    return tiers, standing, (h, ws, wl)


def action_of_batch(P, R, cv, A):
    """action_of for N poses at once (4/11: one call per candidate cost ~50 us, ~100 candidates per frame)."""
    P, R = np.asarray(P, dtype=np.float64), np.asarray(R, dtype=np.float64)
    if not len(P):
        return np.zeros((0, ACT_DIM))
    off = np.clip((P - cv) @ A / OFFSET_M, -1, 1)
    ap = R[:, :, 2] @ A                                    # A.T @ approach, per row
    el = np.degrees(np.arcsin(np.clip(-ap[:, 2], -1, 1)))
    az = np.degrees(np.arctan2(ap[:, 1], ap[:, 0]))
    a0 = np.column_stack([off, az / 90.0, (el - 30.0) / 60.0, np.zeros(len(P))])
    _, R0 = grasp_poses(a0, cv, A)
    roll = np.degrees(np.arctan2(np.einsum('ni,ni->n', R[:, :, 1], -R0[:, :, 0]), np.einsum('ni,ni->n', R[:, :, 1], R0[:, :, 1])))
    roll = (roll + 90.0) % 180.0 - 90.0
    return np.clip(np.column_stack([off, az / 90.0, (el - 30.0) / 60.0, roll / 90.0]), -1, 1)
