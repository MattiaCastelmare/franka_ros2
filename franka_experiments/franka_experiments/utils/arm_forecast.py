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


def arm_features(stamps, positions, velocities, valid, lags):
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
    return np.concatenate((frames.ravel(), shape.ravel(), valid[-1, :1].astype(float)))


def mode_profiles(n_modes):
    """The multiplier (K, T) of the arm's current velocity each mode starts from, at TAU_GRID: it goes on as it
    is, it stops (decaying in 0.15 s), it turns back (reversing in 0.25 s). The network learns the residual
    over them, so a mode keeps its meaning, and a branch of the plan answers for that behaviour."""
    profiles = np.stack((TAU_GRID, 0.15 * (1.0 - np.exp(-TAU_GRID / 0.15)), TAU_GRID - 2.0 * TAU_GRID ** 2))
    if not 1 <= n_modes <= len(profiles):
        raise ValueError(f'n_modes must be in 1..{len(profiles)}')
    return profiles[:n_modes]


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
            self.n_modes = int(data['n_modes'])
            self.layers = [(data[f'weight{i}'], data[f'bias{i}']) for i in range(int(data['n_layers']))]
            self.profiles = data['profiles'][:, :, None, None]

    def __call__(self, stamps, positions, velocities, valid):
        """displacement (K, 1 + T, 4, 3) with the zeros of τ = 0 first, probabilities (K,)."""
        output = mlp_forward(self.layers, arm_features(stamps, positions, velocities, valid, self.lags))
        K, T = self.n_modes, len(TAU_GRID)
        displacement = output[:K * T * 12].reshape(K, T, 4, 3) + self.profiles * (velocities[-1] * valid[-1][:, None])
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

    def __init__(self, mode, prediction_cap_s, velocity_deadband, n_modes=1, model=None, conformal=None, mirror=False):
        """mirror: the model forecasts right arms, a left one goes through it reflected across y = 0."""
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

    def update(self, stamp, positions, velocities, valid, measured):
        """A new state of the arm, (4, 3), (4, 3), (4,), (4,). Only measured keypoints score the
        margin: one the filter just predicts would agree with a constant-velocity forecast."""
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
            displacement, probabilities = self.model(*(np.stack(frames) for frames in zip(*self.history)))
            kept = np.argsort(-probabilities)[:self.n_modes]
            # A branch with next to no weight would leave the QP's Hessian nearly singular on its inputs
            weights = np.maximum(probabilities[kept] / probabilities[kept].sum(), MIN_PROBABILITY)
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
