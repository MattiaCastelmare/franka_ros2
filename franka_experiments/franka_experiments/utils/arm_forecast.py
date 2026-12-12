"""Forecast of a tracked human arm and the conformal margin of the MPC's rows (numpy only, no ROS).

ArmForecaster receives every state the tracker publishes. For the times τ after that state's capture it
gives mpc_commander the 4 keypoints per mode, the most probable first: frozen ('static'), at constant
velocity ('prediction') or from a trained model ('learned': ArmForecastModel, modes of the arm's future
that go on, stop or turn back).

ConformalMargin calibrates online the k of the margin m(τ) = k·σ(τ), σ(τ) being the Kalman forecast's
standard deviation, on the only thing the MPC's rows need: by how much the true distance from a robot point
can fall short of the forecast one. For x, a point of the plan at step k, and d_i(x) its distance from mode i
of the arm at τ_k, when the whole plan has passed and the arm is known, the score of that cycle's forecast is

    S = max_k max_x [ min_i d_i(x) − d_true(x) ] / σ(τ_k),   over the x with min_i d_i(x) < d_activate

positive when the arm came closer than every mode said. With S ≤ q̂ and k = q̂, any plan whose rows hold,
d_i(x) − k·σ(τ_k) ≥ D for every mode i, has d_true(x) ≥ D along the whole horizon: a bound on the very
constraint, where it is in use, not a ball around the arm in every direction (three to four times wider).
In a plan with branches, each branch holds its own mode's rows: the bound is for the input being applied,
common to the branches, and for the branch of the mode that comes true.

scripts/arm_forecast.py trains the model and evaluates all this on tracker replays.

A model trained with the body (6/12/2026) also reads the rest of the person: head, hips, knees and ankles as the
tracker publishes them (BODY_POINTS, NaN where not seen), at BODY_LAG_S before the arm's state (body_features).
A model trained with the robot (7/12/2026) also reads where the robot is relative to the hand at the state's capture
(robot_features): how the person moves near it.
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from franka_experiments.utils.capsule_geometry import CAPSULE_KEYPOINTS, points_to_capsules

FRAME_DT = 1.0 / 30.0                  # [s] the tracker's period: what the model was trained on
TAU_STEP = 2.0 * FRAME_DT
TAU_GRID = TAU_STEP * np.arange(1, 11) # [s] forecast times: 1/15 .. 2/3 s (the MPC asks for ~0.15 .. 0.65)
MAX_FRAME_GAP = 1.5                    # a frame lag frames back counts if within this × lag × FRAME_DT
MIN_PROBABILITY = 0.05                 # of a mode kept, as the weight of its branch in the plan's cost


KIN_LAG = 4                            # frames back for the hand's acceleration (0.13 s)
ARM_REACH = 0.75                       # [m] |hand − shoulder| of a stretched arm (the bags: 0.68 .. 0.77)
N_KIN = 8                              # kinematic cues appended to the input of a model trained with them

# The body (6/12/2026): the points the tracker publishes on its body topic, in this order, in the base frame
BODY_POINTS = ('head', 'left_hip', 'right_hip', 'left_knee', 'right_knee', 'left_ankle', 'right_ankle')
BODY_LAG_S = (0.0, 0.2, 0.5, 1.0)      # [s] before the arm's state, the body instants the model sees
BODY_TOLERANCE_S = 0.04                # a body sample counts for an instant if this close to it
BODY_SCALE = 0.5                       # [m]
N_BODY = len(BODY_LAG_S) * len(BODY_POINTS) * 4
_OWN_FIRST_RIGHT = [0, 2, 1, 4, 3, 6, 5]   # (head, right hip, left hip, ...): the arm's own side first

# The robot (7/12/2026): its control points (the MPC's, the TCP last) at the arm state's capture
ROBOT_SCALE = 0.5                      # [m]
N_ROBOT = 11


def kin_features(p, v, v_past, past_ok, valid, xp=np):
    """Kinematic cues of whether the hand will go on (B, N_KIN), for numpy (xp=np) or torch (xp=torch) alike.

    p, v (B, 4, 3) now, v_past (B, 4, 3) KIN_LAG frames back (past_ok (B,): it exists), valid (B, 4). Scalars only
    (unchanged by the training's rotations and by the mirror of a left arm):
      ext       |hand − shoulder| / ARM_REACH                     how stretched the arm is
      room      reach left along the hand's direction, shoulder fixed [/0.5 m]   (a stretched arm must stop)
      coh_s     the shoulder's velocity along the hand's direction / hand speed  (1: the body comes along)
      coh3      the same, mean of shoulder, elbow, wrist
      acc_along the hand's acceleration along its direction [/5 m/s²] over the last KIN_LAG frames
      acc       its magnitude [/5 m/s²]             (a still hand that accelerates is starting: below the CV's deadband)
      speed     hand speed [/0.5 m/s]
      known     shoulder and hand valid
    The direction terms are 0 below 0.05 m/s, the acceleration ones without the past frame."""
    if xp is np:
        norm = lambda a: np.linalg.norm(a, axis=-1)
        clip, where, sqrt, fl = np.clip, np.where, np.sqrt, (lambda a: a.astype(float))
    else:
        norm = lambda a: xp.linalg.norm(a, dim=-1)
        clip = lambda a, lo, hi: a.clamp(lo, hi)
        where, sqrt, fl = xp.where, xp.sqrt, (lambda a: a.float())
    known = fl(valid[:, 0] & valid[:, 3])
    w = p[:, 3] - p[:, 0]
    sp = norm(v[:, 3])
    moving = fl(sp > 0.05)
    d = v[:, 3] / clip(sp, 1e-6, None)[:, None]
    b = (w * d).sum(-1)
    c = (w * w).sum(-1) - ARM_REACH ** 2
    room = clip((-b + sqrt(clip(b * b - c, 0.0, None))) / 0.5, 0.0, 3.0) * moving
    den = clip(sp, 0.05, None)
    coh_s = clip((v[:, 0] * d).sum(-1) / den, -2.0, 2.0) * moving
    coh3 = clip(((v[:, :3] * d[:, None]).sum(-1) * fl(valid[:, :3])).sum(-1) / 3.0 / den, -2.0, 2.0) * moving
    dv = (v[:, 3] - v_past[:, 3]) / (KIN_LAG * FRAME_DT) * fl(past_ok & valid[:, 3])[:, None]
    acc_along = clip((dv * d).sum(-1) / 5.0, -3.0, 3.0) * moving
    acc = clip(norm(dv) / 5.0, 0.0, 3.0)
    ext = clip(norm(w) / ARM_REACH, 0.0, 2.0)
    out = [ext * known, room * known, coh_s * known, coh3 * known, acc_along, acc, clip(sp / 0.5, 0.0, 6.0), known]
    return xp.stack(out, -1) if xp is not np else np.stack(out, -1)


def arm_features(stamps, positions, velocities, valid, lags, kin=False):
    """The model's input (28·len(lags) + 13,), from the last frames of an arm (oldest first, the last is now).

    For each frame `lag` frames back: the 4 keypoints relative to where they are now [/0.2 m], their
    velocities [/0.5 m/s] and a mask; for the last frame also the keypoints relative to the shoulder
    [/0.3 m] and whether the shoulder is known. No absolute position: the forecast does not depend on
    where the person stands. A frame that is missing (short history, dropped frames), or a keypoint not
    valid then or now, is zeros and 0 in the mask. Positions must not be NaN.
    """
    frames = np.zeros((len(lags), 28))
    for row, lag in enumerate(lags):
        if lag >= len(stamps) or stamps[-1] - stamps[-1 - lag] > MAX_FRAME_GAP * lag * FRAME_DT + 1e-4:
            continue
        mask = valid[-1 - lag] & valid[-1]
        frames[row, :12] = ((positions[-1 - lag] - positions[-1]) * mask[:, None]).ravel() / 0.2
        frames[row, 12:24] = (velocities[-1 - lag] * mask[:, None]).ravel() / 0.5
        frames[row, 24:] = mask
    shape = (positions[-1] - positions[-1, 0]) * (valid[-1] & valid[-1, 0])[:, None] / 0.3
    out = np.concatenate((frames.ravel(), shape.ravel(), valid[-1, :1].astype(float)))
    if not kin:
        return out
    past_ok = KIN_LAG < len(stamps) and stamps[-1] - stamps[-1 - KIN_LAG] <= MAX_FRAME_GAP * KIN_LAG * FRAME_DT + 1e-4
    v_past = velocities[-1 - KIN_LAG] if past_ok else np.zeros((4, 3))
    cues = kin_features(positions[-1][None], velocities[-1][None], v_past[None], np.array([past_ok]),
                        np.asarray(valid[-1], bool)[None])[0]
    return np.concatenate((out, cues))


def body_points_from_keypoints(keypoints, scores, min_score=0.3):
    """BODY_POINTS (n, 7, 3) from 3D COCO keypoints (n, >= 17, 3) and their scores: the head is the mean of
    nose and eyes; NaN where not seen (score below min_score or no depth)."""
    keypoints, scores = np.asarray(keypoints, float), np.asarray(scores, float)
    seen = (scores >= min_score) & np.isfinite(keypoints).all(-1)
    face = np.where(seen[:, :3, None], keypoints[:, :3], 0.0)
    n_face = seen[:, :3].sum(1)
    head = np.where((n_face > 0)[:, None], face.sum(1) / np.maximum(n_face, 1)[:, None], np.nan)
    rest = np.where(seen[:, 11:17, None], keypoints[:, 11:17], np.nan)
    return np.concatenate((head[:, None], rest), axis=1)


def body_features(points, shoulder, shoulder_ok, mirror):
    """The model's body input (N_BODY,) of one arm. points (len(BODY_LAG_S), 7, 3): BODY_POINTS at each
    instant in the base frame, NaN where not seen; shoulder (3,): the arm's shoulder now. Each point relative to
    that shoulder [/BODY_SCALE] and whether it was seen, the arm's own side first (a left arm: mirrored)."""
    points = np.asarray(points, float)
    if mirror:
        flip = np.array([1.0, -1.0, 1.0])
        points, shoulder = points * flip, np.asarray(shoulder, float) * flip
    else:
        points = points[:, _OWN_FIRST_RIGHT]
    seen = np.isfinite(points).all(-1) & bool(shoulder_ok)
    relative = np.where(seen[..., None], (points - shoulder) / BODY_SCALE, 0.0)
    return np.concatenate((relative, seen[..., None].astype(float)), axis=-1).ravel()


def robot_features(points, radii, tcp_velocity, hand, hand_ok):
    """The model's robot input (N_ROBOT,) of one arm, everything in the arm's frame (a left arm mirrored):
    the control point nearest the hand's surface − the hand, that surface distance, the TCP's velocity, TCP − hand
    [/ROBOT_SCALE], and 1 (known); all zero with the hand unknown. points (P, 3), radii (P,): the TCP last."""
    if not hand_ok:
        return np.zeros(N_ROBOT)
    points, hand = np.asarray(points, float), np.asarray(hand, float)
    distance = np.linalg.norm(points - hand, axis=1) - radii
    j = int(distance.argmin())
    return np.concatenate(((points[j] - hand) / ROBOT_SCALE, [distance[j] / ROBOT_SCALE],
                           np.asarray(tcp_velocity, float) / ROBOT_SCALE, (points[-1] - hand) / ROBOT_SCALE, [1.0]))


def mode_profiles(n_modes):
    """The multiplier (K, T) of the arm's current velocity each mode starts from, at TAU_GRID: it goes on as it
    is, it stops (decaying in 0.15 s), it turns back (reversing in 0.25 s). The network learns the residual
    over them, so a mode keeps its meaning, and a branch of the plan answers for that behaviour.
    More than 3 modes (up to 6): the three again, a second mode of each behaviour."""
    profiles = np.stack((TAU_GRID, 0.15 * (1.0 - np.exp(-TAU_GRID / 0.15)), TAU_GRID - 2.0 * TAU_GRID ** 2))
    if not 1 <= n_modes <= 2 * len(profiles):
        raise ValueError(f'n_modes must be in 1..{2 * len(profiles)}')
    return np.concatenate((profiles, profiles))[:n_modes]


START_ACC_MAX = 5.0                    # [m/s²] the hand's acceleration a 'go on' anchor extrapolates, at most
START_ACC_S = 0.2                      # [s] for how long it does (then constant velocity)
STOP_DEFAULT_S = 0.3                   # [s] a 'stop' anchor not past a peak: linear to 0 in this (as far as the 0.15 s decay)
STOP_ONSET_SHARE = 0.2                 # of the peak speed: where a reach begins, looking back for its start
STOP_ONSET_PHASE = 0.5 - math.sqrt(0.25 - math.sqrt(STOP_ONSET_SHARE) / 4.0)   # the min-jerk phase at that speed (0.128)
STOP_PHASE_MAX = 0.9                   # the latest phase used (the bell's tail: the speed says little of the distance)
STOP_DURATION_S = (0.3, 3.0)           # [s] of a whole reach, its bounds


def state_anchors(x, n_modes, lags, xp=np):
    """The modes' anchors (B, K, T, 4, 3) from the model's input x (B, n_in) of arm_features (numpy or torch alike):
    what the network adds its residual to, from the state of the arm instead of the current velocity alone.
      go on       v·τ + a·g(τ): the hand's acceleration over the last KIN_LAG frames (its decelerating part dropped:
                  that is the stop's) for START_ACC_S at most: a still hand that starts is not frozen at 0
      stop        past a peak of the hand's speed, the rest of a minimum-jerk reach (Flash & Hogan): its speed is a
                  symmetric bell, so the time from the onset (STOP_ONSET_SHARE of the peak speed) to the peak gives
                  the whole duration D and the phase now; every keypoint keeps its own velocity, scaled along
                  the bell. Not past a peak: the velocity falls linearly to 0 in STOP_DEFAULT_S
      turn back   as mode_profiles
    Velocities are x's (masked, /0.5), so the training's rotations and the mirror of a left arm hold."""
    lags = list(lags)
    L, B = len(lags), x.shape[0]
    frames = x[:, :28 * L].reshape(B, L, 28)
    vel = frames[:, :, 12:24].reshape(B, L, 4, 3) * 0.5
    mask = frames[:, :, 24:28]
    if xp is np:
        norm = lambda a: np.linalg.norm(a, axis=-1)
        clip, where, argmax = np.clip, np.where, (lambda a: np.argmax(a, axis=1))
        tensor = lambda a: np.asarray(a, dtype=float)
        take = lambda a, i: np.take_along_axis(a, i[:, None], axis=1)[:, 0]
        stack = lambda xs: np.stack(xs, axis=1)
    else:
        norm = lambda a: xp.linalg.norm(a, dim=-1)
        clip = lambda a, lo, hi: a.clamp(lo, hi)
        where, argmax = xp.where, (lambda a: xp.argmax(a, dim=1))
        tensor = lambda a: xp.as_tensor(np.asarray(a, dtype=np.float32), device=x.device)
        take = lambda a, i: a.gather(1, i[:, None])[:, 0]
        stack = lambda xs: xp.stack(xs, dim=1)
    taus = tensor(TAU_GRID)[None, :, None, None]                       # (1, T, 1, 1)
    v = vel[:, 0]                                                      # (B, 4, 3) now
    # go on: the acceleration KIN_LAG frames back, without its part against the motion of then and now (a hand
    # that just stopped would otherwise be sent back)
    back = lags.index(KIN_LAG)
    a = (vel[:, 0] - vel[:, back]) / (KIN_LAG * FRAME_DT) * mask[:, back, :, None]
    motion = v + vel[:, back] * mask[:, back, :, None]
    speed = norm(motion)[..., None]
    direction = motion / clip(speed, 1e-6, None)
    along = (a * direction).sum(-1, keepdims=True)
    a = a - where((along < 0) & (speed > 0.03), along, 0.0 * along) * direction
    a = a * clip(START_ACC_MAX / clip(norm(a)[..., None], 1e-6, None), None, 1.0)
    t_acc = clip(taus, None, START_ACC_S)
    g = 0.5 * t_acc ** 2 + START_ACC_S * (taus - t_acc)                # (1, T, 1, 1)
    go = v[:, None] * taus + a[:, None] * g
    # stop: the hand's speed over the history, the peak and the reach's onset before it
    s = norm(vel[:, :, 3]) * mask[:, :, 3]                             # (B, L), lag 0 first
    t_back = tensor([lag * FRAME_DT for lag in lags])[None] + 0.0 * s  # (B, L)
    peak = argmax(s)
    s_peak, t_peak = take(s, peak), take(t_back, peak)
    before = (t_back > t_peak[:, None]) & (s < STOP_ONSET_SHARE * s_peak[:, None])   # older than the peak, slow: onset
    before = before.astype(float) if xp is np else before.float()
    # the first such lag; none in the history: the reach began before it
    t_onset = where(before.sum(-1) > 0, take(t_back, argmax(before)), t_back[:, -1])
    past_peak = ((s_peak > 0.3) & (s[:, 0] < 0.9 * s_peak))[:, None, None, None]
    D = clip((t_onset - t_peak) / (0.5 - STOP_ONSET_PHASE), *STOP_DURATION_S)[:, None, None, None]
    phase = clip(0.5 + t_peak[:, None, None, None] / D, 0.5, STOP_PHASE_MAX)
    bell = lambda u: 30.0 * u ** 2 * (1.0 - u) ** 2                   # d/du of the min-jerk 10u³ − 15u⁴ + 6u⁵
    path = lambda u: u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    ahead = clip(phase + taus / D, None, 1.0)
    reach_rest = v[:, None] * (D / bell(phase)) * (path(ahead) - path(phase))
    t_in = clip(taus, None, STOP_DEFAULT_S)
    decay = v[:, None] * (t_in - t_in ** 2 / (2.0 * STOP_DEFAULT_S))
    stop = where(past_peak, reach_rest, decay)
    turn = v[:, None] * (taus - 2.0 * taus ** 2)
    return stack([go, stop, turn][:n_modes])


def sigma_along_horizon(P_pp, P_pv, P_vv, valid, taus):
    """[m] (N,) the Kalman forecast's standard deviation at the times τ, over the arm's valid keypoints, in
    any one direction: sqrt(tr(Σ_pp + τ(Σ_pv + Σ_pvᵀ) + τ²Σ_vv) / 3), averaged in variance."""
    if not valid.any():
        return np.ones(len(taus))
    variance = np.trace(P_pp[valid], axis1=1, axis2=2).mean() + 2.0 * taus * np.trace(P_pv[valid], axis1=1, axis2=2).mean() \
        + taus ** 2 * np.trace(P_vv[valid], axis1=1, axis2=2).mean()
    return np.sqrt(np.maximum(variance / 3.0, 1e-6))


def mlp_forward(layers, x):
    """A ReLU network given as [(weight, bias), ...]."""
    for weight, bias in layers[:-1]:
        x = np.maximum(weight @ x + bias, 0.0)
    weight, bias = layers[-1]
    return weight @ x + bias


class ArmForecastModel:
    """The trained forecast (a file of scripts/arm_forecast.py train): an MLP on arm_features of a right arm,
    with K modes of the keypoints' displacement at TAU_GRID (residuals over mode_profiles) and their
    probabilities."""

    def __init__(self, path):
        with np.load(path) as data:
            if not np.allclose(data['tau_grid'], TAU_GRID):
                raise ValueError(f'{path}: trained with other forecast times')
            self.lags = tuple(int(lag) for lag in data['lags'])
            self.kin = bool(data['kin']) if 'kin' in data.files else False
            # 'profiles': mode_profiles × current velocity | 'state': state_anchors (5/12/2026)
            self.anchors = str(data['anchors']) if 'anchors' in data.files else 'profiles'
            self.robot = bool(data['robot']) if 'robot' in data.files else False   # robot_features appended
            self.body = bool(data['body']) if 'body' in data.files else False   # body_features after them
            self.n_modes = int(data['n_modes'])
            self.layers = [(data[f'weight{i}'], data[f'bias{i}']) for i in range(int(data['n_layers']))]
            self.profiles = data['profiles'][:, :, None, None]

    def __call__(self, stamps, positions, velocities, valid, body=None, robot=None):
        """displacement (K, 1 + T, 4, 3) with the zeros of τ = 0 first, probabilities (K,). body: body_features
        of the arm (a model with the body and none given: nothing of the body seen); robot: robot_features (none
        given: not known)."""
        x = arm_features(stamps, positions, velocities, valid, self.lags, self.kin)
        if self.robot:
            x = np.concatenate((x, np.zeros(N_ROBOT) if robot is None else robot))
        if self.body:
            x = np.concatenate((x, np.zeros(N_BODY) if body is None else body))
        output = mlp_forward(self.layers, x)
        K, T = self.n_modes, len(TAU_GRID)
        if self.anchors == 'state':
            anchor = state_anchors(x[None], K, self.lags)[0]
        else:
            anchor = self.profiles * (velocities[-1] * valid[-1][:, None])
        displacement = output[:K * T * 12].reshape(K, T, 4, 3) + anchor
        logits = output[K * T * 12:]
        probabilities = np.exp(logits - logits.max())
        return np.concatenate((np.zeros((K, 1, 4, 3)), displacement), axis=1), probabilities / probabilities.sum()


class ConformalMargin:
    """Adaptive conformal inference (Gibbs & Candès 2021) of one arm's k, in m(τ) = k·σ(τ).

    Online, on the last `window` scores, one per cycle with a robot point near:
        q̂ = the ⌈(n+1)(1−α_t)⌉-th smallest score   (+inf above n, −inf below 1)
        α_{t+1} = α_t + γ(α − err_t),   err_t = 1 if S_t > the q̂ in force when the forecast was made

    A forecast is scored once its plan has passed, so up to d ≈ τ_N / dt updates are on their way and α_t
    stays within [−(d+1)γ, 1+(d+1)γ]. Summing the updates, for ANY sequence of scores:
        |mean(err) − α| ≤ (max(α, 1−α) + (d+1)γ) / (γT)   over T scores
    A long-run frequency, not a bound on each instant: a sudden gesture can leave the margin.

    The score takes the modes kept when the forecast was made, whichever they are: dropping an
    improbable mode can only raise the scores, and the quantile follows.

    observe() scores against the tracker's own state, the only truth there is online.
    """

    def __init__(self, alpha, gamma, window, min_scores, d_activate, capsule_radii):
        self.alpha, self.gamma, self.window, self.min_scores = float(alpha), float(gamma), int(window), int(min_scores)
        self.d_activate = float(d_activate)
        self.capsule_radii = np.asarray(capsule_radii, dtype=float)
        self.level = self.alpha                  # α_t
        self.quantile = np.nan                   # q̂, NaN until min_scores scores
        self.largest = np.inf                    # the largest score in the window
        self.scores = np.zeros(self.window)      # ring buffer
        self.count = 0                           # scores seen
        self.scored = 0                          # scores compared with a q̂ (T above)
        self.misses = 0                          # of which above it
        self.pending = deque()                   # forecasts whose plan has not passed yet, oldest first

    def add_forecast(self, made, taus, keypoints, valid, points, point_radii, sigmas):
        """One cycle's forecast: made its capture stamp, taus (N,), keypoints (M, N, 4, 3), valid (4,),
        the plan's points (N, P, 3) with point_radii (P,), the forecast's σ(τ) (N,)."""
        ends = np.array(CAPSULE_KEYPOINTS)
        distances = points_to_capsules(points, point_radii, keypoints[:, :, ends[:, 0]], keypoints[:, :, ends[:, 1]],
                                       self.capsule_radii)[0].min(axis=0)     # (N, P, C), of the closest mode
        self.pending.append(dict(targets=made + np.asarray(taus), distances=distances, valid=valid, points=points,
                                 point_radii=point_radii, sigmas=sigmas, quantile=self.quantile,
                                 done=np.zeros(len(taus), dtype=bool), worst=-np.inf))

    def observe(self, stamp, positions, valid):
        """The arm at stamp, (4, 3) and (4,): scores the steps that come true now; a forecast whose plan has
        passed gives its score, the worst of its steps."""
        while self.pending and stamp > self.pending[0]['targets'][-1] + FRAME_DT:
            finished = self.pending.popleft()
            if np.isfinite(finished['worst']):
                self._add_score(finished['worst'], finished['quantile'])
        ends = np.array(CAPSULE_KEYPOINTS)
        for forecast in self.pending:
            usable = (forecast['valid'] & valid)[ends].all(axis=1)
            if not usable.any():
                continue
            for k in np.flatnonzero((np.abs(stamp - forecast['targets']) <= 0.5 * FRAME_DT) & ~forecast['done']):
                forecast['done'][k] = True
                predicted = forecast['distances'][k][:, usable].min(axis=1)
                near = predicted < self.d_activate
                if near.any():
                    true = points_to_capsules(forecast['points'][k], forecast['point_radii'], positions[ends[usable, 0]],
                                              positions[ends[usable, 1]], self.capsule_radii[usable])[0].min(axis=1)
                    forecast['worst'] = max(forecast['worst'], (predicted - true)[near].max() / forecast['sigmas'][k])

    def _add_score(self, score, quantile):
        if not np.isnan(quantile):
            miss = score > quantile
            self.scored += 1
            self.misses += miss
            self.level += self.gamma * (self.alpha - miss)
        self.scores[self.count % self.window] = score
        self.count += 1
        n = min(self.count, self.window)
        self.largest = self.scores[:n].max()
        if n >= self.min_scores:
            rank = math.ceil((n + 1) * (1.0 - self.level)) - 1
            if rank >= n:
                self.quantile = np.inf
            elif rank < 0:
                self.quantile = -np.inf
            else:
                self.quantile = np.partition(self.scores[:n], rank)[rank]

    def factor(self):
        """k = q̂, never negative, NaN until calibrated. Where q̂ is +inf (a run of misses took α_t to 0), the
        largest score in the window: no finite margin promises more than what has been seen, and a jump of the
        margin to its cap would throw the plan off its rows. Only a new largest score can then be a miss the
        count above does not see: the evaluation counts them, against the margin in force."""
        return max(min(self.quantile, self.largest), 0.0) if not np.isnan(self.quantile) else np.nan


class ArmForecaster:
    """One tracked arm: the state of its last frames, its forecast modes and their margins."""

    def __init__(self, mode, prediction_cap_s, velocity_deadband, n_modes=1, model=None, conformal=None, mirror=False,
                 stable_order=False):
        """mirror: the model forecasts right arms, a left one goes through it reflected across y = 0.
        stable_order (5/12/2026): with all the model's modes kept, mode i stays mode i of the model (go on, stop, turn
        back) instead of being sorted by probability each frame: a branch of the MPC answers for the same behaviour
        from one plan to the next (sorted, a rank swap swapped the branches' contents under their warm start)."""
        if (mode == 'learned') != (model is not None):
            raise ValueError("a model goes with mode 'learned', and only with it")
        if model is None and n_modes != 1:
            raise ValueError("several modes need mode 'learned'")
        if model is not None and n_modes > model.n_modes:
            raise ValueError(f'the model has {model.n_modes} modes, asked for {n_modes}')
        self.mode = mode
        self.prediction_cap_s = float(prediction_cap_s)
        self.velocity_deadband = float(velocity_deadband)
        self.n_modes = int(n_modes)
        self.model = model
        self.conformal = conformal
        self.flip = np.array([1.0, -1.0 if mirror else 1.0, 1.0])
        self.history = deque(maxlen=model.lags[-1] + 1 if model else 1)   # (stamp, p, v, valid), oldest first
        self.positions = np.zeros((4, 3))
        self.velocities = np.zeros((4, 3))                    # deadband applied
        self.valid = np.zeros(4, dtype=bool)
        # The n_modes kept, the most probable first
        self.probabilities = np.full(self.n_modes, 1.0 / self.n_modes)
        self.displacement = np.zeros((self.n_modes, 1 + len(TAU_GRID), 4, 3))
        self.stable_order = bool(stable_order) and model is not None and self.n_modes == model.n_modes
        self.modes = np.arange(self.n_modes)                  # the model's index of each mode kept
        self.raw_probabilities = self.probabilities.copy()    # of the modes kept, renormalised, before the floor
        self.body_history = deque()                           # (stamp, BODY_POINTS (7, 3)), oldest first

    def add_body(self, stamp, points):
        """The person's BODY_POINTS (7, 3) in the base frame (NaN: not seen) at a capture stamp. Kept for the
        longest BODY_LAG_S; the arm's state of the same frame should come after it."""
        if self.body_history and stamp <= self.body_history[-1][0]:
            if stamp == self.body_history[-1][0]:
                return
            self.body_history.clear()                         # the stamps went back: a bag looped
        self.body_history.append((float(stamp), np.asarray(points, float)))
        while self.body_history[0][0] < stamp - BODY_LAG_S[-1] - 2.0 * BODY_TOLERANCE_S:
            self.body_history.popleft()

    def body_input(self, stamp, shoulder, shoulder_ok):
        """body_features of this arm at its state's stamp, from the body samples kept."""
        points = np.full((len(BODY_LAG_S), len(BODY_POINTS), 3), np.nan)
        if self.body_history:
            stamps = np.array([s for s, _ in self.body_history])
            for k, lag in enumerate(BODY_LAG_S):
                i = int(np.argmin(np.abs(stamps - (stamp - lag))))
                if abs(stamps[i] - (stamp - lag)) <= BODY_TOLERANCE_S:
                    points[k] = self.body_history[i][1]
        return body_features(points, shoulder, shoulder_ok, mirror=self.flip[1] < 0)

    def update(self, stamp, positions, velocities, valid, measured, robot=None):
        """A new state of the arm, (4, 3), (4, 3), (4,), (4,). Only measured keypoints score the
        margin: one the filter just predicts would agree with a constant-velocity forecast. robot: (control points
        (P, 3), radii (P,), TCP velocity (3,)) in the base frame at the state's capture, for a model that reads it
        (MpcHumans.robot_at; None: not known)."""
        positions, velocities = np.nan_to_num(positions), np.nan_to_num(velocities)
        if self.history and stamp <= self.history[-1][0]:     # the stamps went back: a bag looped
            self.history.clear()
            if self.conformal is not None:
                self.conformal.pending.clear()
        self.history.append((stamp, positions * self.flip, velocities * self.flip, valid))
        # Below the deadband the arm is still: Kalman noise must not push the forecast
        speed = np.linalg.norm(velocities, axis=1, keepdims=True)
        self.positions = positions
        self.velocities = velocities * np.clip(1.0 - self.velocity_deadband / np.maximum(speed, 1e-9), 0.0, None)
        self.valid = valid
        if self.model is not None:
            history = (np.stack(frames) for frames in zip(*self.history))
            extra = {}
            if getattr(self.model, 'body', False):
                extra['body'] = self.body_input(stamp, positions[0], valid[0])
            if getattr(self.model, 'robot', False) and robot is not None:
                points, radii, tcp_velocity = robot
                extra['robot'] = robot_features(points * self.flip, radii, tcp_velocity * self.flip,
                                                positions[3] * self.flip, valid[3])
            displacement, probabilities = self.model(*history, **extra)
            kept = np.arange(self.n_modes) if self.stable_order else np.argsort(-probabilities)[:self.n_modes]
            self.modes = kept
            self.raw_probabilities = probabilities[kept] / probabilities[kept].sum()
            # A branch with next to no weight would leave the QP's Hessian nearly singular on its inputs
            weights = np.maximum(self.raw_probabilities, MIN_PROBABILITY)
            self.probabilities = weights / weights.sum()
            self.displacement = displacement[kept] * self.flip
        if self.conformal is not None:
            self.conformal.observe(stamp, positions, valid & measured)

    def forecast(self, taus):
        """The keypoints (M, len(taus), 4, 3) at the times τ after the last state's capture."""
        taus = np.asarray(taus, dtype=float)
        if self.mode == 'static':
            return np.broadcast_to(self.positions, (1, len(taus), 4, 3))
        if self.mode == 'prediction':
            return (self.positions + np.minimum(taus, self.prediction_cap_s)[:, None, None] * self.velocities)[None]
        # Linear between the model's forecast times, held after the last one
        steps = np.minimum(taus, TAU_GRID[-1]) / TAU_STEP
        j = np.minimum(steps.astype(int), len(TAU_GRID) - 1)
        w = (steps - j)[:, None, None]
        return self.positions + self.displacement[:, j] + w * (self.displacement[:, j + 1] - self.displacement[:, j])

    def add_to_calibration(self, taus, keypoints, points, point_radii, sigmas):
        """This cycle's forecast (M, N, 4, 3) at taus (N,) with its σ(τ) (N,), and the plan's points (N, P, 3), to
        be scored when it comes true. Returns the margins k·σ(τ) (N,) in force [m], NaN until calibrated or
        without a conformal margin."""
        if self.conformal is None or not self.history:
            return np.full(len(taus), np.nan)
        self.conformal.add_forecast(self.history[-1][0], taus, keypoints, self.valid, points, point_radii, sigmas)
        return self.conformal.factor() * sigmas

    def conformal_summary(self):
        """For the MPC's summary line: the share of misses so far and the k in force."""
        if not self.conformal.scored:
            return 'conformal calibrating'
        return (f'conformal miss {100.0 * self.conformal.misses / self.conformal.scored:.1f}% '
                f'(alpha {100.0 * self.conformal.alpha:.1f}%), k {self.conformal.factor():.2f}')
