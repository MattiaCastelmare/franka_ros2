"""utils/arm_forecast.py: the forecast of a tracked arm and the conformal margin of the MPC's rows.

- 'static' and 'prediction' are the forecasts mpc_commander always had; 'learned' follows the
  model between its forecast times, the most probable mode first.
- The model's input has no absolute position, and masks what is missing.
- The conformal margin scores the error of the distance at the plan's points over σ(τ), with its sign, only
  where a row can be, the worst of the plan: the ⌈(n+1)(1−α)⌉-th smallest score, judged against the q̂ in
  force when the forecast was made, and the long-run bound on the misses for ANY sequence, delayed feedback
  included.
- scripts/arm_forecast.py: its batches are what the node computes, and the file it trains and writes
  forecasts a known motion.
"""

import math
import os
import sys

import numpy as np
import pytest

from franka_experiments.utils.arm_forecast import (
    BODY_LAG_S, BODY_POINTS, FRAME_DT, N_BODY, N_ROBOT, TAU_GRID, ArmForecaster, ArmForecastModel, ConformalMargin,
    arm_features, body_features, body_points_from_keypoints, mode_profiles, robot_features, sigma_along_horizon,
    state_anchors)

P = np.array([[0.0, 0.0, 1.0], [0.3, 0.0, 1.0], [0.6, 0.0, 1.0], [0.8, 0.0, 1.0]])
V = np.array([[0.0, 0.1, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -2.0]])
ALL = np.ones(4, dtype=bool)
T = len(TAU_GRID)
LAGS = tuple(range(0, 30, 2))
N = 3                                      # steps of the plan in the conformal tests
TAUS = FRAME_DT * np.array([3.0, 6.0, 9.0])
ROBOT = np.array([[0.45, 0.3, 1.0]])       # a robot point 0.3 m from the forearm's axis, along +y
NO_RADII = np.zeros(3)


class FakeModel:
    """Mode 0: every keypoint moves along +x as x = τ² (a curve, to see the interpolation). Mode 1: along
    −x, and more probable. Mode 2: frozen, the least probable."""

    n_modes = 3
    lags = LAGS

    def __call__(self, stamps, positions, velocities, valid):
        displacement = np.zeros((3, 1 + T, 4, 3))
        displacement[0, 1:, :, 0] = TAU_GRID[:, None] ** 2
        displacement[1, 1:, :, 0] = -TAU_GRID[:, None] ** 2
        return displacement, np.array([0.3, 0.6, 0.1])


def conformal(alpha=0.1, gamma=0.0, window=100, min_scores=1, d_activate=0.5):
    return ConformalMargin(alpha, gamma, window, min_scores, d_activate, NO_RADII)


def forecast_and_observe(margin, made, offset, *, step=0, modes=None, points=ROBOT, truth_valid=ALL, made_valid=ALL, sigma=1.0):
    """A forecast at `made` of the arm where it is (or at the given modes' offsets along y), then the arm at
    the time of `step`, offset from where it was; then the plan has passed and its score counts."""
    modes = [0.0] if modes is None else modes
    keypoints = np.stack([np.tile(P + [0.0, y, 0.0], (N, 1, 1)) for y in modes])
    margin.add_forecast(made, TAUS, keypoints, made_valid, np.tile(points, (N, 1, 1)), np.zeros(len(points)), np.full(N, sigma))
    margin.observe(made + TAUS[step], P + np.asarray(offset), truth_valid)
    margin.observe(made + TAUS[-1] + 2.0 * FRAME_DT, P, np.zeros(4, dtype=bool))


# ── Forecasts ──

def test_static_leaves_the_arm_where_it_is():
    forecaster = ArmForecaster('static', 0.3, 0.15)
    forecaster.update(1.0, P, V, ALL, ALL)
    assert np.array_equal(forecaster.forecast([0.1, 0.5]), np.tile(P, (1, 2, 1, 1)))


@pytest.mark.parametrize('tau, shift', [(0.1, 0.1), (0.3, 0.3), (0.6, 0.3)])
def test_prediction_is_the_capped_constant_velocity_with_the_deadband(tau, shift):
    forecaster = ArmForecaster('prediction', 0.3, 0.15)
    forecaster.update(1.0, P, V, ALL, ALL)
    moved = V * np.clip(1.0 - 0.15 / np.linalg.norm(V, axis=1, keepdims=True), 0.0, None)
    assert np.allclose(moved[0], 0.0)    # the shoulder is below the deadband
    assert np.allclose(forecaster.forecast([tau]), (P + shift * moved)[None, None])


def test_learned_keeps_the_most_probable_modes_first():
    forecaster = ArmForecaster('learned', 0.3, 0.15, n_modes=2, model=FakeModel())
    forecaster.update(1.0, P, V, ALL, ALL)
    assert forecaster.probabilities == pytest.approx([2.0 / 3.0, 1.0 / 3.0])
    x = forecaster.forecast(TAU_GRID)[:, :, 3, 0] - P[3, 0]
    assert np.allclose(x[0], -TAU_GRID ** 2) and np.allclose(x[1], TAU_GRID ** 2)


def test_stable_order_keeps_the_model_order_of_its_modes():
    class Swapping(FakeModel):
        def __call__(self, *frame):
            displacement, _ = super().__call__(*frame)
            return displacement, np.array([0.2, 0.7, 0.1])

    sorted_ = ArmForecaster('learned', 0.3, 0.15, n_modes=3, model=Swapping())
    stable = ArmForecaster('learned', 0.3, 0.15, n_modes=3, model=Swapping(), stable_order=True)
    for forecaster in (sorted_, stable):
        forecaster.update(1.0, P, V, ALL, ALL)
    assert list(sorted_.modes) == [1, 0, 2] and list(stable.modes) == [0, 1, 2]
    assert stable.raw_probabilities == pytest.approx([0.2, 0.7, 0.1])
    assert np.allclose(stable.forecast(TAU_GRID)[[1, 0, 2]], sorted_.forecast(TAU_GRID))
    # Fewer modes than the model's: the most probable are kept, sorted, as before
    partial = ArmForecaster('learned', 0.3, 0.15, n_modes=2, model=Swapping(), stable_order=True)
    partial.update(1.0, P, V, ALL, ALL)
    assert list(partial.modes) == [1, 0]


def test_a_mode_kept_never_has_next_to_no_weight():
    class Sure(FakeModel):
        def __call__(self, *frame):
            return super().__call__(*frame)[0], np.array([1e-6, 1.0 - 2e-6, 1e-6])

    forecaster = ArmForecaster('learned', 0.3, 0.15, n_modes=3, model=Sure())
    forecaster.update(1.0, P, V, ALL, ALL)
    assert forecaster.probabilities.min() >= 0.04 and forecaster.probabilities.sum() == pytest.approx(1.0)


def test_learned_follows_the_model_and_holds_after_its_last_time():
    forecaster = ArmForecaster('learned', 0.3, 0.15, model=FakeModel())
    forecaster.update(1.0, P, V, ALL, ALL)
    x = lambda tau: -(forecaster.forecast([tau])[0, 0, 3, 0] - P[3, 0])    # mode 1, the most probable
    assert x(TAU_GRID[3]) == pytest.approx(TAU_GRID[3] ** 2)
    assert x(0.5 * (TAU_GRID[3] + TAU_GRID[4])) == pytest.approx(0.5 * (TAU_GRID[3] ** 2 + TAU_GRID[4] ** 2))
    assert x(0.5 * TAU_GRID[0]) == pytest.approx(0.5 * TAU_GRID[0] ** 2)
    assert x(10.0) == pytest.approx(TAU_GRID[-1] ** 2)


def test_modes_and_model_go_together():
    with pytest.raises(ValueError):
        ArmForecaster('learned', 0.3, 0.15)
    with pytest.raises(ValueError):
        ArmForecaster('prediction', 0.3, 0.15, model=FakeModel())
    with pytest.raises(ValueError, match='several modes'):
        ArmForecaster('prediction', 0.3, 0.15, n_modes=2)
    with pytest.raises(ValueError, match='3 modes'):
        ArmForecaster('learned', 0.3, 0.15, n_modes=4, model=FakeModel())


# ── The model's input ──

def frames(n, valid=ALL):
    rng = np.random.default_rng(0)
    return (FRAME_DT * np.arange(n), P + rng.normal(0.0, 0.05, (n, 4, 3)), rng.normal(0.0, 0.5, (n, 4, 3)),
            np.tile(valid, (n, 1)))


def by_frame(x):
    """arm_features' output as (lags, delta 12 + velocity 12 + mask 4)."""
    return x[:28 * len(LAGS)].reshape(len(LAGS), 28)


def test_the_input_has_no_absolute_position():
    stamps, p, v, valid = frames(30)
    assert np.allclose(arm_features(stamps, p, v, valid, LAGS), arm_features(stamps, p + [1.0, -2.0, 0.5], v, valid, LAGS))


def test_what_is_missing_is_zeros_and_masked():
    x = by_frame(arm_features(*frames(1), LAGS))   # only the last frame
    assert x[0, 24:].all() and not x[1:].any()

    stamps, p, v, valid = frames(30)
    valid[:, 2] = False                            # the wrist is never valid
    x = by_frame(arm_features(stamps, p, v, valid, LAGS))
    assert not x[:, 26].any() and not x[:, 6:9].any() and not x[:, 18:21].any()

    stamps, p, v, valid = frames(30)
    stamps[:-1] -= 1.0                             # a second lost just before the last frame
    assert not by_frame(arm_features(stamps, p, v, valid, LAGS))[1:].any()


# ── The conformal margin ──

def test_sigma_along_horizon_is_the_kalman_forecast_in_any_one_direction():
    I = np.eye(3)[None]
    P_pp, P_pv, P_vv = 0.01 ** 2 * np.tile(I, (4, 1, 1)), 0.0001 * np.tile(I, (4, 1, 1)), 0.2 ** 2 * np.tile(I, (4, 1, 1))
    sigmas = sigma_along_horizon(P_pp, P_pv, P_vv, ALL, np.array([0.0, 0.5]))
    assert sigmas == pytest.approx([0.01, np.sqrt(0.01 ** 2 + 2 * 0.5 * 0.0001 + 0.25 * 0.2 ** 2)])
    P_vv[0] *= 100.0                       # a keypoint not valid does not count
    no_shoulder = np.array([False, True, True, True])
    assert sigma_along_horizon(P_pp, P_pv, P_vv, no_shoulder, np.array([0.5]))[0] == pytest.approx(sigmas[1])
    assert sigma_along_horizon(P_pp, P_pv, P_vv, np.zeros(4, dtype=bool), np.array([0.5, 0.6])) == pytest.approx(1.0)


@pytest.mark.parametrize('offset, score', [([0.0, 0.1, 0.0], 0.1), ([0.0, -0.1, 0.0], -0.1), ([0.1, 0.0, 0.0], 0.0)])
def test_the_score_is_how_much_closer_the_arm_came_at_the_robots_point(offset, score):
    """Toward the point: positive. Away: negative. Along the arm, the distance does not change: nothing."""
    margin = conformal()
    forecast_and_observe(margin, 0.0, offset)
    assert margin.count == 1
    assert margin.scores[0] == pytest.approx(score, abs=1e-9)


def test_the_score_takes_the_mode_that_said_closest_and_the_worst_point():
    margin = conformal()
    # Modes at y = 0 and 0.2: from the point at y = 0.3 they say 0.3 and 0.1. The arm goes to y = 0.05: 0.25
    forecast_and_observe(margin, 0.0, [0.0, 0.05, 0.0], modes=[0.0, 0.2])
    assert margin.scores[0] == pytest.approx(0.1 - 0.25)
    margin = conformal()
    # Two points, either side of the arm, which goes toward the second by 0.1
    points = np.array([[0.45, 0.3, 1.0], [0.45, -0.3, 1.0]])
    forecast_and_observe(margin, 0.0, [0.0, -0.1, 0.0], points=points)
    assert margin.scores[0] == pytest.approx(0.1)


def test_the_score_of_a_plan_is_its_worst_step_over_sigma():
    margin = conformal()
    keypoints = np.tile(P, (1, N, 1, 1))
    points = np.tile(ROBOT, (N, 1, 1))
    margin.add_forecast(0.0, TAUS, keypoints, ALL, points, np.zeros(1), np.array([0.1, 0.2, 0.5]))
    margin.observe(TAUS[0], P + [0.0, 0.01, 0.0], ALL)       # 0.01 / 0.1 = 0.1
    margin.observe(TAUS[1], P + [0.0, 0.08, 0.0], ALL)       # 0.08 / 0.2 = 0.4, the worst
    margin.observe(TAUS[2], P + [0.0, 0.1, 0.0], ALL)        # 0.1 / 0.5 = 0.2
    assert margin.count == 0                                 # the plan has not passed yet
    margin.observe(TAUS[2] + 2.0 * FRAME_DT, P, ALL)
    assert margin.count == 1 and margin.scores[0] == pytest.approx(0.4)


def test_only_points_where_a_row_can_be_score():
    margin = conformal(d_activate=0.25)
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0])      # 0.3 m from every forecast: no row there
    assert margin.count == 0


def test_only_capsules_known_then_and_now_count():
    # The forearm says 0.3 m, but with the wrist not known only the upper arm counts: its end (0.3, 0)
    # is 0.335 m from the point, 0.25 m when the arm has come 0.1 m closer
    margin = conformal()
    no_wrist = np.array([True, True, False, True])
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0], truth_valid=no_wrist)
    assert margin.count == 1
    assert margin.scores[0] == pytest.approx(np.hypot(0.15, 0.3) - 0.25)
    margin = conformal()
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0], truth_valid=np.array([False, True, False, True]))
    assert margin.count == 0


def test_the_quantile_is_the_conformal_rank_of_the_scores():
    margin = conformal(alpha=0.2, min_scores=5)
    scores = np.array([0.05, 0.01, 0.04, 0.02, 0.03, 0.06, 0.09, 0.08, 0.07])
    for i, score in enumerate(scores):
        assert np.isnan(margin.quantile) == (i < 5)
        forecast_and_observe(margin, float(i), [0.0, score, 0.0])
    # rank ⌈(n+1)(1−α)⌉ = ⌈10·0.8⌉ = 8 of 9
    assert margin.quantile == pytest.approx(0.08)


def test_the_rank_beyond_the_window_counts_as_covered_with_the_largest_score_as_factor():
    margin = conformal(alpha=0.01)
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0])
    assert margin.quantile == np.inf
    assert margin.factor() == pytest.approx(0.1)

    margin = conformal(alpha=1.5)
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0])
    assert margin.quantile == -np.inf
    assert margin.factor() == 0.0


def test_the_factor_is_never_negative_and_nan_until_calibrated():
    margin = conformal()
    assert np.isnan(margin.factor())
    margin.quantile, margin.largest = -0.02, 1.0
    assert margin.factor() == 0.0
    margin.quantile = 0.5
    assert margin.factor() == 0.5


def test_the_window_forgets():
    margin = conformal(alpha=0.5, window=4)
    for i, score in enumerate([0.2, 0.2, 0.2, 0.2, 0.01, 0.01, 0.01, 0.01]):
        forecast_and_observe(margin, float(i), [0.0, score, 0.0])
    assert margin.quantile == pytest.approx(0.01) and margin.largest == pytest.approx(0.01)


def test_a_miss_is_judged_against_the_quantile_in_force_when_the_forecast_was_made():
    margin = conformal(alpha=0.5, gamma=0.1)
    forecast_and_observe(margin, 0.0, [0.0, 0.1, 0.0])
    assert margin.quantile == pytest.approx(0.1)
    keypoints, points = np.tile(P, (1, N, 1, 1)), np.tile(ROBOT, (N, 1, 1))
    margin.add_forecast(1.0, TAUS, keypoints, ALL, points, np.zeros(1), np.ones(N))
    margin.add_forecast(1.2, TAUS, keypoints, ALL, points, np.zeros(1), np.ones(N))   # made with 0.1
    # The earlier forecast finishes first and makes the quantile grow
    margin.observe(1.0 + TAUS[0], P + [0.0, 0.25, 0.0], ALL)
    margin.observe(1.0 + TAUS[-1] + 2.0 * FRAME_DT, P, np.zeros(4, dtype=bool))
    margin.scored, margin.misses = 0, 0
    assert margin.quantile > 0.2
    margin.observe(1.2 + TAUS[1], P + [0.0, 0.2, 0.0], ALL)
    margin.observe(1.2 + TAUS[-1] + 2.0 * FRAME_DT, P, np.zeros(4, dtype=bool))
    assert margin.scored == margin.misses == 1


@pytest.mark.parametrize('alpha, gamma', [(0.1, 0.005), (0.1, 0.05), (0.3, 0.02)])
@pytest.mark.parametrize('sequence', ['heavy tailed', 'bursts', 'always growing'])
def test_the_long_run_share_of_misses_keeps_the_bound_for_any_sequence(alpha, gamma, sequence):
    rng = np.random.default_rng(1)
    margin = ConformalMargin(alpha, gamma, 200, 1, 10.0, NO_RADII)
    n_frames = 6000
    forecaster = ArmForecaster('static', 0.3, 0.15, conformal=margin)
    for i in range(n_frames):
        size = {'heavy tailed': 0.01 * rng.standard_cauchy() ** 2,
                'bursts': 0.5 if i // 300 % 2 else 0.01,
                'always growing': 0.001 * i}[sequence]
        forecaster.update(FRAME_DT * i, P + np.clip(size, 0.0, 5.0) * rng.normal(0.0, 1.0, (4, 3)), V, ALL, ALL)
        forecaster.add_to_calibration(TAUS, forecaster.forecast(TAUS), np.tile(ROBOT, (N, 1, 1)), np.zeros(1), np.ones(N))
    d = math.ceil(TAUS[-1] / FRAME_DT) + 1
    bound = (max(alpha, 1.0 - alpha) + (d + 1) * gamma) / (gamma * margin.scored)
    assert margin.scored > 5000 and abs(margin.misses / margin.scored - alpha) <= bound


def test_margins_in_force_come_with_the_forecast_and_nan_without_a_conformal_margin():
    forecaster = ArmForecaster('prediction', 0.3, 0.15, conformal=conformal(min_scores=1))
    forecaster.update(1.0, P, V, ALL, ALL)
    points = np.tile(ROBOT, (N, 1, 1))
    sigmas = np.array([0.1, 0.2, 0.3])
    assert np.isnan(forecaster.add_to_calibration(TAUS, forecaster.forecast(TAUS), points, np.zeros(1), sigmas)).all()
    forecaster.conformal.quantile, forecaster.conformal.largest = 0.5, 1.0
    assert forecaster.add_to_calibration(TAUS, forecaster.forecast(TAUS), points, np.zeros(1), sigmas) == pytest.approx(0.5 * sigmas)
    assert len(forecaster.conformal.pending) == 2
    plain = ArmForecaster('static', 0.3, 0.15)
    plain.update(1.0, P, V, ALL, ALL)
    assert np.isnan(plain.add_to_calibration(TAUS, plain.forecast(TAUS), points, np.zeros(1), sigmas)).all()


def test_only_measured_keypoints_score_the_margin():
    margin = conformal(d_activate=5.0)
    forecaster = ArmForecaster('static', 0.3, 0.15, conformal=margin)
    points = np.tile(ROBOT, (N, 1, 1))
    for i in range(60):
        forecaster.update(FRAME_DT * i, P + 0.01 * i, V, ALL, np.zeros(4, dtype=bool))
        forecaster.add_to_calibration(TAUS, forecaster.forecast(TAUS), points, np.zeros(1), np.ones(N))
    assert margin.count == 0


def test_stamps_going_back_start_a_new_history():
    margin = conformal(d_activate=5.0)
    forecaster = ArmForecaster('static', 0.3, 0.15, conformal=margin)
    points = np.tile(ROBOT, (N, 1, 1))
    for i in range(30):
        forecaster.update(100.0 + FRAME_DT * i, P, V, ALL, ALL)
        forecaster.add_to_calibration(TAUS, forecaster.forecast(TAUS), points, np.zeros(1), np.ones(N))
    count = margin.count
    assert count > 0
    forecaster.update(10.0, P, V, ALL, ALL)
    assert len(forecaster.history) == 1 and len(margin.pending) == 0 and margin.count == count


# ── Training ──

def replay_like_tracks():
    """An arm on a circle of radius 0.3 m at 1 Hz, as replay tracks: the motion is in the velocity's history."""
    t = FRAME_DT * np.arange(1500)
    w = 2.0 * np.pi
    circle = lambda s: 0.3 * np.stack((np.cos(w * s), np.sin(w * s), 0.0 * s), axis=-1)
    positions = np.stack([circle(t)] * 4, axis=1) + P
    velocities = np.stack([0.3 * w * np.stack((-np.sin(w * t), np.cos(w * t), 0.0 * t), axis=-1)] * 4, axis=1)
    truth = np.stack([np.stack([circle(t + tau)] * 4, axis=1) + P for tau in TAU_GRID], axis=1)
    return dict(bag='circle', t=t, positions=positions, velocities=velocities, valid=np.ones((1500, 4), dtype=bool),
                truth=truth, truth_ok=np.ones((1500, T, 4), dtype=bool))


def test_the_training_batches_are_what_the_node_computes():
    torch = pytest.importorskip('torch')
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    from arm_forecast import HISTORY_LAGS, Frames

    track = replay_like_tracks()
    rng = np.random.default_rng(3)
    track['valid'] = rng.random((1500, 4)) > 0.1
    track['positions'] = track['positions'] + rng.normal(0.0, 0.01, track['positions'].shape)
    track['t'] = track['t'].copy()
    track['t'][700:] += 0.2                        # a gap in the track
    other = dict(track, t=track['t'][:40], positions=track['positions'][:40], velocities=track['velocities'][:40],
                 valid=track['valid'][:40], truth=track['truth'][:40], truth_ok=track['truth_ok'][:40])
    frames = Frames([other, track], HISTORY_LAGS, 'cpu')
    for i in (0, 5, 39, 40, 41, 45, 100, 700, 705, 1200):        # 40 is the second track's first frame
        x = frames.batch(torch.tensor([i]))[0][0].numpy()
        tr, j = (other, i) if i < 40 else (track, i - 40)
        first = max(j - HISTORY_LAGS[-1], 0)
        expected = arm_features(tr['t'][first:j + 1], tr['positions'][first:j + 1], tr['velocities'][first:j + 1],
                                tr['valid'][first:j + 1], HISTORY_LAGS)
        assert np.allclose(x, expected, atol=1e-5), i


def test_the_trained_file_forecasts_a_known_motion(tmp_path):
    pytest.importorskip('torch')
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'scripts'))
    from arm_forecast import train_all

    track = replay_like_tracks()
    path = str(tmp_path / 'model.npz')
    train_all({'circle': [track]}, [], out=path, hidden=64, depth=2, modes=2, steps=600)
    model = ArmForecastModel(path)
    assert model.n_modes == 2 and model.lags == LAGS
    forecaster = ArmForecaster('learned', 0.3, 0.15, n_modes=2, model=model)
    errors, frozen = [], []
    for i in range(1200, 1500):
        forecaster.update(track['t'][i], track['positions'][i], track['velocities'][i], ALL, ALL)
        closest = np.linalg.norm(forecaster.forecast(TAU_GRID[4:5])[:, 0] - track['truth'][i, 4], axis=2).mean(axis=1).min()
        errors.append(closest)
        frozen.append(np.linalg.norm(track['positions'][i] - track['truth'][i, 4], axis=1).mean())
    assert np.mean(errors) < 0.25 * np.mean(frozen)
    assert forecaster.probabilities.sum() == pytest.approx(1.0)


def test_the_modes_start_from_what_their_names_say():
    goes_on, stops, turns_back = mode_profiles(3)
    assert np.allclose(goes_on, TAU_GRID)
    assert np.all(np.diff(stops) > 0.0) and stops[-1] < 0.15 and stops[0] > 0.0
    assert turns_back.max() == pytest.approx(0.125, abs=0.005) and turns_back[-1] < -0.2
    assert mode_profiles(1).shape == (1, T)
    assert np.allclose(mode_profiles(6)[3:], mode_profiles(3))
    with pytest.raises(ValueError):
        mode_profiles(7)


def test_a_mode_is_its_profile_times_the_velocity_plus_the_networks_residual(tmp_path):
    n_out = 3 * (T * 12 + 1)
    bias = np.zeros(n_out)
    bias[:T * 12] = 0.01                         # a residual of 1 cm in every coordinate of mode 0
    path = str(tmp_path / 'model.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=np.array(LAGS), n_modes=3, n_layers=1, profiles=mode_profiles(3),
             weight0=np.zeros((n_out, 28 * len(LAGS) + 13)), bias0=bias)
    model = ArmForecastModel(path)
    assert model.anchors == 'profiles'                           # a file of before the anchors
    valid = np.array([True, True, True, False])
    displacement, probabilities = model(np.array([1.0]), P[None], V[None], valid[None])
    assert displacement.shape == (3, 1 + T, 4, 3) and np.all(displacement[:, 0] == 0.0)
    assert probabilities == pytest.approx(np.full(3, 1.0 / 3.0))
    assert np.allclose(displacement[0, 3, 0], TAU_GRID[2] * V[0] + 0.01)
    assert np.allclose(displacement[1, 3, 1], mode_profiles(3)[1, 2] * V[1])
    assert np.allclose(displacement[2, 3, 3], 0.0)                # a keypoint not valid has no velocity to go on with


def min_jerk_reach(t_now, duration, distance=0.4, start=0.2):
    """A minimum-jerk reach of the hand (and 0.7 of it at the wrist) along +x, seen at t_now: arm_features of the
    last 31 frames, and the hand's true displacement at TAU_GRID."""
    t = t_now - FRAME_DT * np.arange(30, -1, -1)
    phase = lambda time: np.clip((time - start) / duration, 0.0, 1.0)
    path = lambda u: distance * u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    speed = distance / duration * 30.0 * phase(t) ** 2 * (1.0 - phase(t)) ** 2
    positions, velocities = np.tile(P, (31, 1, 1)), np.zeros((31, 4, 3))
    for k, share in ((2, 0.7), (3, 1.0)):
        positions[:, k, 0] += share * path(phase(t))
        velocities[:, k, 0] = share * speed
    x = arm_features(t, positions, velocities, np.ones((31, 4), dtype=bool), LAGS)
    return x, path(phase(t_now + TAU_GRID)) - path(phase(t_now))


def test_the_go_on_anchor_takes_the_start_of_a_reach_and_never_its_braking():
    x, truth = min_jerk_reach(0.3, 0.8)                         # just started: 18 cm/s, accelerating
    go, stop, _ = state_anchors(x[None], 3, LAGS)[0][:, :, 3, 0]
    speed = x[12 + 9] * 0.5
    assert np.all(go > speed * TAU_GRID) and np.all(go <= truth + 0.01)   # beyond constant velocity, not beyond the truth
    x, _ = min_jerk_reach(1.1, 0.8)                             # stopped 0.1 s ago, braking in the history
    # (2 cm left at 0.67 s: the last 2.4 cm/s of braking, below where a direction is told from noise)
    assert np.allclose(state_anchors(x[None], 3, LAGS)[0][:, :, 3], 0.0, atol=0.025)


def test_the_stop_anchor_ends_where_the_reach_ends():
    for duration, t_now in ((0.8, 0.8), (1.4, 1.1), (1.4, 1.2)):  # past the peak of the speed
        x, truth = min_jerk_reach(t_now, duration)
        stop = state_anchors(x[None], 3, LAGS)[0][1, :, 3, 0]
        assert stop[-1] == pytest.approx(truth[-1], abs=0.015), (duration, t_now)
        assert np.all(np.diff(stop) >= -1e-9)
    x, _ = min_jerk_reach(0.5, 0.8)                             # before the peak: the 0.3 s linear decay
    stop = state_anchors(x[None], 3, LAGS)[0][1, :, 3, 0]
    assert stop[-1] == pytest.approx(x[12 + 9] * 0.5 * 0.15, rel=1e-6)


def test_state_anchors_are_the_same_in_torch():
    torch = pytest.importorskip('torch')
    rng = np.random.default_rng(0)
    X = np.stack([arm_features(np.arange(31) * FRAME_DT, rng.normal(0.0, 0.2, (31, 4, 3)), rng.normal(0.0, 0.6, (31, 4, 3)),
                               rng.random((31, 4)) > 0.1, LAGS) for _ in range(32)]
                 + [min_jerk_reach(t, 1.4)[0] for t in (0.3, 0.6, 1.1)])   # (1.2: two equal peak samples, a tie)
    expected = state_anchors(X, 3, LAGS)
    got = state_anchors(torch.as_tensor(X, dtype=torch.float32), 3, LAGS, xp=torch).numpy()
    assert np.allclose(got, expected, atol=1e-4)


def test_a_state_anchored_model_adds_its_residual_to_the_anchors(tmp_path):
    n_out = 3 * (T * 12 + 1)
    path = str(tmp_path / 'model.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=np.array(LAGS), n_modes=3, n_layers=1, profiles=mode_profiles(3), anchors='state',
             weight0=np.zeros((n_out, 28 * len(LAGS) + 13)), bias0=np.zeros(n_out))
    model = ArmForecastModel(path)
    assert model.anchors == 'state'
    stamps = np.arange(31) * FRAME_DT
    positions, velocities = np.tile(P, (31, 1, 1)), np.tile(V, (31, 1, 1))
    displacement, _ = model(stamps, positions, velocities, np.ones((31, 4), dtype=bool))
    x = arm_features(stamps, positions, velocities, np.ones((31, 4), dtype=bool), LAGS)
    assert np.allclose(displacement[:, 1:], state_anchors(x[None], 3, LAGS)[0])


def test_a_mirrored_arm_goes_through_the_model_reflected():
    class Echo(FakeModel):
        def __call__(self, stamps, positions, velocities, valid):
            self.seen = positions[-1].copy()
            displacement = np.zeros((3, 1 + T, 4, 3))
            displacement[:, 1:, :, 1] = 0.1
            return displacement, np.array([0.6, 0.3, 0.1])

    model = Echo()
    forecaster = ArmForecaster('learned', 0.3, 0.15, model=model, mirror=True)
    forecaster.update(1.0, P + [0.0, 0.2, 0.0], V, ALL, ALL)
    assert np.allclose(model.seen[:, 1], -0.2)
    assert np.allclose(forecaster.forecast(TAU_GRID[:1])[0, 0, :, 1], 0.2 - 0.1)


def test_a_model_of_other_forecast_times_is_refused(tmp_path):
    path = str(tmp_path / 'other.npz')
    np.savez(path, tau_grid=TAU_GRID * 2.0, lags=np.array(LAGS))
    with pytest.raises(ValueError, match='forecast times'):
        ArmForecastModel(path)


# ── the body (6/12/2026) ──

# A person standing at x = 1 facing -x, shoulders at y = ±0.2: head, L hip, R hip, L knee, R knee, L ankle, R ankle
STANDING = np.array([[1.0, 0.0, 1.65], [1.0, 0.1, 0.95], [1.0, -0.1, 0.95], [1.0, 0.1, 0.5], [1.0, -0.1, 0.5],
                     [1.0, 0.1, 0.08], [1.0, -0.1, 0.08]])


def test_the_body_points_are_head_hips_knees_ankles_and_nan_where_not_seen():
    keypoints = np.zeros((1, 17, 3))
    keypoints[0, :3] = [[0.0, 0.0, 1.7], [0.0, 0.04, 1.74], [0.0, -0.04, 1.74]]   # nose, eyes
    keypoints[0, 11:17] = STANDING[1:]
    scores = np.ones((1, 17))
    scores[0, 1] = 0.1                                       # an eye not seen: the head is the rest of the face
    scores[0, 15] = 0.2                                      # the left ankle not seen
    points = body_points_from_keypoints(keypoints, scores)[0]
    assert points.shape == (len(BODY_POINTS), 3)
    assert np.allclose(points[0], [0.0, -0.02, 1.72])
    assert np.allclose(points[1:5], STANDING[1:5]) and np.isnan(points[5]).all() and np.allclose(points[6], STANDING[6])


def test_the_body_input_of_a_left_arm_is_the_mirrored_right_ones():
    """A person symmetric about y = 0: the left arm (mirrored) sees its own side first exactly as the right arm."""
    at = np.repeat(STANDING[None], len(BODY_LAG_S), axis=0)
    right = body_features(at, np.array([1.0, -0.2, 1.4]), True, mirror=False)
    left = body_features(at, np.array([1.0, 0.2, 1.4]), True, mirror=True)
    assert right.shape == (N_BODY,) and np.allclose(left, right)
    by_point = right.reshape(len(BODY_LAG_S), len(BODY_POINTS), 4)
    assert np.allclose(by_point[0, 1, :3], (STANDING[2] - [1.0, -0.2, 1.4]) / 0.5)   # own (right) hip first
    assert np.all(by_point[..., 3] == 1.0)


def test_what_of_the_body_is_not_seen_is_zeros_and_masked():
    at = np.repeat(STANDING[None], len(BODY_LAG_S), axis=0)
    at[2, 5] = np.nan
    x = body_features(at, np.array([1.0, -0.2, 1.4]), True, mirror=False).reshape(len(BODY_LAG_S), len(BODY_POINTS), 4)
    assert np.all(x[2, 6] == 0.0)                            # the left ankle is the right arm's 'other' ankle: 6
    assert x[2, 5, 3] == 1.0
    assert np.all(body_features(at, np.zeros(3), False, mirror=False) == 0.0)   # no shoulder: nothing


def test_the_forecaster_gives_its_model_the_body_at_the_lags_before_the_arm(tmp_path):
    class Seen(FakeModel):
        body = True

        def __call__(self, stamps, positions, velocities, valid, body=None):
            self.body_seen = body
            return super().__call__(stamps, positions, velocities, valid)

    model = Seen()
    forecaster = ArmForecaster('learned', 0.3, 0.15, n_modes=3, model=model)
    for k in range(40):                                      # 30 Hz, the person walking along +y
        forecaster.add_body(k * FRAME_DT, STANDING + [0.0, 0.3 * k * FRAME_DT, 0.0])
    now = 39 * FRAME_DT
    shoulder = P[0]
    forecaster.update(now, P, V, ALL, ALL)
    expected = np.stack([STANDING + [0.0, 0.3 * round((now - lag) / FRAME_DT) * FRAME_DT, 0.0] for lag in BODY_LAG_S])
    assert np.allclose(model.body_seen, body_features(expected, shoulder, True, mirror=False))


def test_a_model_with_the_body_reads_it_after_the_arm_input(tmp_path):
    n_in = 28 * len(LAGS) + 13 + N_BODY
    n_out = 3 * (T * 12 + 1)
    weight = np.zeros((n_out, n_in))
    weight[0, n_in - N_BODY] = 1.0                           # mode 0, τ0, keypoint 0, x: the head's x input
    path = str(tmp_path / 'body.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=np.array(LAGS), n_modes=3, n_layers=1, profiles=mode_profiles(3),
             weight0=weight, bias0=np.zeros(n_out), body=True)
    model = ArmForecastModel(path)
    assert model.body
    body = np.zeros(N_BODY)
    body[0] = 0.25
    no_velocity = np.zeros((1, 4, 3))
    displacement, _ = model(np.array([1.0]), P[None], no_velocity, ALL[None], body=body)
    assert displacement[0, 1, 0, 0] == pytest.approx(0.25)
    displacement, _ = model(np.array([1.0]), P[None], no_velocity, ALL[None])   # no body: nothing seen
    assert displacement[0, 1, 0, 0] == pytest.approx(0.0)


ARM_ROBOT = np.array([[0.5, 0.0, 1.0], [0.9, 0.3, 1.0], [1.0, 0.0, 1.2]])   # control points, the TCP last
ARM_ROBOT_RADII = np.array([0.05, 0.25, 0.05])


def test_the_robot_input_is_its_nearest_surface_and_tcp_relative_to_the_hand():
    """The nearest point counts the radius: the fat one 0.36 m away (0.11 to its surface) beats the thin one at 0.3."""
    hand = np.array([0.8, 0.0, 1.0])
    x = robot_features(ARM_ROBOT, ARM_ROBOT_RADII, np.array([0.0, 0.5, 0.0]), hand, True)
    assert x.shape == (N_ROBOT,)
    assert np.allclose(x[:3], (ARM_ROBOT[1] - hand) / 0.5)
    assert x[3] == pytest.approx((np.hypot(0.1, 0.3) - 0.25) / 0.5)
    assert np.allclose(x[4:7], [0.0, 1.0, 0.0]) and np.allclose(x[7:10], (ARM_ROBOT[2] - hand) / 0.5) and x[10] == 1.0
    assert np.all(robot_features(ARM_ROBOT, ARM_ROBOT_RADII, np.zeros(3), hand, False) == 0.0)   # no hand: nothing


def test_the_forecaster_gives_its_model_the_robot_mirrored_with_a_left_arm():
    """The robot in the base frame: a left arm's model input is the right arm's of the world mirrored at y = 0."""
    class Seen(FakeModel):
        robot = True

        def __call__(self, stamps, positions, velocities, valid, robot=None):
            self.robot_seen = robot
            return super().__call__(stamps, positions, velocities, valid)

    mirror = np.array([1.0, -1.0, 1.0])
    tcp_velocity = np.array([0.1, 0.4, 0.0])
    seen = []
    for left in (False, True):
        model = Seen()
        forecaster = ArmForecaster('learned', 0.3, 0.15, n_modes=3, model=model, mirror=left)
        f = mirror if left else np.ones(3)
        forecaster.update(1.0, P * f, V * f, ALL, ALL, robot=(ARM_ROBOT * f, ARM_ROBOT_RADII, tcp_velocity * f))
        seen.append(model.robot_seen)
    assert np.allclose(seen[0], robot_features(ARM_ROBOT, ARM_ROBOT_RADII, tcp_velocity, P[3], True))
    assert np.allclose(seen[1], seen[0])


def test_a_model_with_the_robot_reads_it_after_the_arm_input_and_before_the_body(tmp_path):
    n_in = 28 * len(LAGS) + 13 + N_ROBOT + N_BODY
    n_out = 3 * (T * 12 + 1)
    weight = np.zeros((n_out, n_in))
    weight[0, 28 * len(LAGS) + 13 + 3] = 1.0                 # mode 0, τ0, keypoint 0, x: the robot's distance
    weight[1, n_in - N_BODY] = 1.0                           # ... y: the head's x
    path = str(tmp_path / 'robot.npz')
    np.savez(path, tau_grid=TAU_GRID, lags=np.array(LAGS), n_modes=3, n_layers=1, profiles=mode_profiles(3),
             weight0=weight, bias0=np.zeros(n_out), body=True, robot=True)
    model = ArmForecastModel(path)
    assert model.robot and model.body
    robot, body = np.zeros(N_ROBOT), np.zeros(N_BODY)
    robot[3], body[0] = 0.4, 0.25
    no_velocity = np.zeros((1, 4, 3))
    displacement, _ = model(np.array([1.0]), P[None], no_velocity, ALL[None], body=body, robot=robot)
    assert displacement[0, 1, 0, :2] == pytest.approx([0.4, 0.25])
    displacement, _ = model(np.array([1.0]), P[None], no_velocity, ALL[None])   # no robot given: not known
    assert displacement[0, 1, 0, 0] == pytest.approx(0.0)
