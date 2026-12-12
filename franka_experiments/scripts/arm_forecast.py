#!/usr/bin/env python3
"""The human arm forecast and conformal margin of mpc_commander: training and offline evaluation.

INPUT
-----
Replay .npz of ``human_kf_consistency.py replay``, one per bag: the HumanArmStates the real tracker
published and the measured keypoints. Truth = the measured keypoints (median of 3, no filter), as in
cbf_human_replay.py and mpc_human_replay.py. For the pre-training, the output of
``arm_forecast_data.py simulate``: motion capture seen through a simulation of the tracker.

train  An MLP (utils/arm_forecast.py runs it with numpy only; the training needs torch and a GPU helps).
       Each frame of each arm is one sample, a left arm mirrored into a right one, each batch rotated
       about the vertical (the input has no absolute position).
         output   K modes of the 4 keypoints' displacement at TAU_GRID, as residuals over a profile of the
                  current velocity (goes on, stops, turns back), and their probabilities
         modes    winner takes all over whole trajectories: only the mode closest to what happened
                  learns from a sample (WTA_RELAX of the loss goes to the others)
       First on the motion capture alone (--pretrain, once), then fine-tuned on half replays, half
       motion capture. --leave-one-out DIR: one model per replay, trained on the others (DIR/<bag>.npz
       has never seen <bag>); --out FILE: on all the replays, the one the robot uses.

eval   Runs the real ArmForecaster frame by frame, as the node does: the margin is calibrated online on
       the tracker's own state, at the points of the arm of the recording (standing in for the plan), and
       scored here against the measured keypoints.
         forecast error  static, constant velocity, the most probable mode, the mode closest to what happened
         margin          k·σ(τ) with k fixed or calibrated, on constant velocity and on the modes
       A miss: the true distance at a robot point where a row can be came below forecast − margin. Also
       split by the arm's speed when the forecast was made. Each replay uses the model that has not seen it.

USAGE (inside the ROS container, workspace sourced, this checkout on PYTHONPATH)
--------------------------------------------------------------------------------
    R=/ros2_ws/experiment_logs/replays; BAGS="$R/cbf_final.npz $R/cbf_human.npz $R/cbf_new.npz $R/varied.npz $R/pick_place.npz"
    python3 scripts/arm_forecast.py train $BAGS --pretrain $DATA/mocap.npz $DATA/lab.npz --leave-one-out $R/forecast_loo
    python3 scripts/arm_forecast.py eval $BAGS --leave-one-out $R/forecast_loo
    python3 scripts/arm_forecast.py train $BAGS --pretrain $DATA/mocap.npz $DATA/lab.npz --out config/arm_forecast.npz
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from cbf_human_replay import Recording  # noqa: E402
from franka_experiments.utils.arm_forecast import (  # noqa: E402
    FRAME_DT, KIN_LAG, MAX_FRAME_GAP, N_KIN, TAU_GRID, ArmForecaster, kin_features, ArmForecastModel, ConformalMargin, mode_profiles, sigma_along_horizon, state_anchors)
from franka_experiments.utils.capsule_geometry import CAPSULE_KEYPOINTS, points_to_capsules  # noqa: E402

HISTORY_LAGS = tuple(range(0, 30, 2))   # frames back the model sees: 1 s
TAU_FRAMES = np.round(TAU_GRID / FRAME_DT).astype(int)
WTA_RELAX = 0.05                        # share of the trajectory loss that goes to all the modes
HUBER_DELTA = 0.05                      # [m]
PROBABILITY_WEIGHT = 0.01               # of the cross entropy on who won
STILL_SPEED, MOVING_SPEED = 0.1, 0.3    # [m/s] of a capsule's faster end, for the split of the misses
REPORT_TAUS = (1, 2, 4, 5, 8)           # indices in TAU_GRID: 0.13, 0.20, 0.33, 0.40, 0.60 s
MIRROR = np.array([1.0, -1.0, 1.0])     # the left arm, as a right one


def load_replay(path):
    """A replay's tracks, one per side, in the arm's own frame (a left one mirrored): t, positions,
    velocities, valid, measured, cov, truth (n, T, 4, 3), truth_ok (n, T, 4), bag, side."""
    rec = Recording(path)
    tracks = []
    q = np.stack([np.interp(rec.t, rec.jt, rec.jq[:, j]) for j in range(rec.jq.shape[1])], axis=1)
    for side in rec.sides:
        pub = rec.pub[side]
        frames = np.flatnonzero(pub['pub'])
        t = rec.t[frames]
        truth = [rec.truth(t + tau)[side] for tau in TAU_GRID]
        flip = MIRROR if side == 'left' else np.ones(3)
        tracks.append(dict(
            bag=rec.name, side=side, t=t, positions=np.nan_to_num(pub['pos'][frames]) * flip,
            velocities=np.nan_to_num(pub['vel'][frames]) * flip, valid=pub['valid'][frames],
            measured=pub['measured'][frames], cov=np.nan_to_num(pub['cov'][frames]),
            truth=np.nan_to_num(np.stack([pos for pos, _ in truth], axis=1)) * flip,
            truth_ok=np.stack([ok for _, ok in truth], axis=1) & pub['valid'][frames][:, None], q=q[frames], flip=flip))
    return tracks


def load_motion(path):
    """The tracks of arm_forecast_data.py simulate: t, positions, velocities, valid, clean (n, 4, 3).
    Every array is read once (an npz reads it again at each access) and every slice copied, in float32:
    a view would keep the whole array in memory."""
    with np.load(path) as data:
        lengths, p, v, valid, clean = data['n'], data['p'], data['v'], data['valid'], data['clean']
    flips = ((slice(0, 4), MIRROR.astype(np.float32)), (slice(4, 8), np.ones(3, dtype=np.float32)))
    tracks, start = [], 0
    for n in lengths:
        n = int(n)
        take = slice(start, start + n)
        start += n
        for keypoints, flip in flips:
            tracks.append(dict(t=FRAME_DT * np.arange(n), positions=p[take][:, keypoints] * flip, velocities=v[take][:, keypoints] * flip,
                               valid=valid[take][:, keypoints].copy(), clean=clean[take][:, keypoints] * flip))
    return tracks


# ═════════════════════════════════════════════════════════════════════════════
#  train
# ═════════════════════════════════════════════════════════════════════════════

class Frames:
    """Samples of some tracks on the training device: what arm_features computes, for whole batches."""

    def __init__(self, tracks, lags, device, kin=False):
        import torch
        self.kin = kin
        self.torch, self.device = torch, device
        as_float = lambda key: torch.as_tensor(np.concatenate([tr[key] for tr in tracks]), dtype=torch.float32, device=device)
        lengths = [len(tr['t']) for tr in tracks]
        starts = np.cumsum([0] + lengths[:-1])
        self.n = sum(lengths)
        self.t = torch.as_tensor(np.concatenate([tr['t'] - tr['t'][0] for tr in tracks]), dtype=torch.float32, device=device)
        self.p, self.v = as_float('positions'), as_float('velocities')
        self.valid = torch.as_tensor(np.concatenate([tr['valid'] for tr in tracks]), device=device)
        self.first = torch.as_tensor(np.repeat(starts, lengths), device=device)
        self.last = self.first + torch.as_tensor(np.repeat(lengths, lengths), device=device) - 1
        self.lags = torch.as_tensor(lags, device=device)
        self.ahead = torch.as_tensor(TAU_FRAMES, device=device)
        self.clean = as_float('clean') if 'clean' in tracks[0] else None
        if self.clean is None:
            self.truth = as_float('truth')
            self.truth_ok = torch.as_tensor(np.concatenate([tr['truth_ok'] for tr in tracks]), device=device)

    def batch(self, idx, yaw=None):
        """Inputs x (B, 28·L + 13) as arm_features, displacement to the truth (B, T, 4, 3), where it counts."""
        torch = self.torch
        B = len(idx)
        ids = idx[:, None] - self.lags
        inside = ids >= self.first[idx][:, None]
        ids = ids.clamp(min=0)
        fresh = self.t[idx][:, None] - self.t[ids] <= MAX_FRAME_GAP * self.lags * FRAME_DT + 1e-4
        now, valid_now = self.p[idx], self.valid[idx]
        mask = self.valid[ids] & valid_now[:, None] & (inside & fresh)[..., None]
        delta = (self.p[ids] - now[:, None]) * mask[..., None] / 0.2
        velocity = self.v[ids] * mask[..., None] / 0.5
        shape = (now - now[:, :1]) * (valid_now & valid_now[:, :1])[..., None] / 0.3
        if self.clean is None:
            target, ok = self.truth[idx] - now[:, None], self.truth_ok[idx]
        else:
            ahead = idx[:, None] + self.ahead
            target = self.clean[ahead.clamp(max=self.n - 1)] - now[:, None]
            ok = (ahead <= self.last[idx][:, None])[..., None] & valid_now[:, None]
        if yaw is not None:
            c, s = yaw.cos(), yaw.sin()
            R = torch.zeros(B, 3, 3, device=self.device)
            R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
            rotate = lambda v: (v.view(B, -1, 3) @ R).view(v.shape)
            delta, velocity, shape, target = rotate(delta), rotate(velocity), rotate(shape), rotate(target)
        frames = torch.cat((delta.flatten(2), velocity.flatten(2), mask.float()), dim=2)
        x = torch.cat((frames.flatten(1), shape.flatten(1), valid_now[:, :1].float()), dim=1)
        if self.kin:
            # scalars: computed before or after the rotation alike (as arm_features: KIN_LAG frames back)
            back = idx - KIN_LAG
            past_ok = (back >= self.first[idx]) & (self.t[idx] - self.t[back.clamp(min=0)]
                                                   <= MAX_FRAME_GAP * KIN_LAG * FRAME_DT + 1e-4)
            cues = kin_features(now, self.v[idx], self.v[back.clamp(min=0)], past_ok, valid_now, xp=torch)
            x = torch.cat((x, cues.float()), dim=1)
        return x, target, ok


def forecast_loss(output, x, target, ok, modes, anchors='profiles'):
    """Winner takes all on whole trajectories and cross entropy on who won.
    A mode is the output plus its anchor: its profile times the current velocity (x[:, 12:24], the first frame's,
    /0.5), or state_anchors of x."""
    import torch
    from torch.nn import functional as F
    B, T = len(output), len(TAU_GRID)
    if anchors == 'state':
        anchor = state_anchors(x, modes, HISTORY_LAGS, xp=torch)
    else:
        profiles = torch.as_tensor(mode_profiles(modes), dtype=torch.float32, device=output.device).view(1, modes, T, 1, 1)
        anchor = profiles * (0.5 * x[:, 12:24]).view(B, 1, 1, 4, 3)
    traj = output[:, :modes * T * 12].view(B, modes, T, 4, 3) + anchor
    logits = output[:, modes * T * 12:]
    error = traj - target[:, None]
    huber = F.huber_loss(error, torch.zeros_like(error), delta=HUBER_DELTA, reduction='none').sum(dim=-1)
    used = ok[:, None]
    per_mode = (huber * used).sum(dim=(2, 3)) / used.sum(dim=(2, 3)).clamp(min=1)
    winner = per_mode.detach().argmin(dim=1)
    rows = torch.arange(B, device=output.device)
    trajectory = (1.0 - WTA_RELAX) * per_mode[rows, winner] + WTA_RELAX * per_mode.mean(dim=1)
    probability = F.cross_entropy(logits, winner, reduction='none')
    has_truth = ok.any(dim=(1, 2)).float()
    return ((trajectory + PROBABILITY_WEIGHT * probability) * has_truth).sum() / has_truth.sum().clamp(min=1)


def build_network(n_in, hidden, depth, modes, device):
    from torch import nn
    layers, n = [], n_in
    for _ in range(depth):
        layers += [nn.Linear(n, hidden), nn.ReLU(), nn.Dropout(0.1)]
        n = hidden
    last = nn.Linear(n, modes * len(TAU_GRID) * 12 + modes)
    nn.init.normal_(last.weight, std=1e-4)       # it starts from the profiles
    nn.init.zeros_(last.bias)
    return nn.Sequential(*layers, last).to(device)


def fit(net, data, steps, lr, batch_size, modes, anchors='profiles'):
    """Trains net on data: [(Frames, share of each batch), ...]."""
    import torch
    device = next(net.parameters()).device
    optimizer = torch.optim.AdamW(net.parameters(), lr=lr, weight_decay=1e-3)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, max_lr=lr, total_steps=steps, pct_start=0.1)
    net.train()
    for _ in range(steps):
        loss = 0.0
        for frames, share in data:
            n = max(int(batch_size * share), 1)
            idx = torch.randint(0, frames.n, (n,), device=device)
            x, target, ok = frames.batch(idx, yaw=2.0 * math.pi * torch.rand(n, device=device))
            loss = loss + share * forecast_loss(net(x), x, target, ok, modes, anchors)
        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(net.parameters(), 5.0)
        optimizer.step()
        schedule.step()
    net.eval()


def save_model(net, path, modes, bags, kin=False, anchors='profiles', body=False, robot=False):
    """The file ArmForecastModel reads (body / robot: trained with body_features / robot_features appended)."""
    from torch import nn
    layers = [layer for layer in net if isinstance(layer, nn.Linear)]
    arrays = dict(tau_grid=TAU_GRID, lags=np.array(HISTORY_LAGS), n_modes=modes, n_layers=len(layers), profiles=mode_profiles(modes),
                  bags=np.array(sorted(bags)), kin=bool(kin), anchors=str(anchors), body=bool(body),
                  robot=bool(robot))
    for i, layer in enumerate(layers):
        arrays[f'weight{i}'] = layer.weight.detach().cpu().numpy()
        arrays[f'bias{i}'] = layer.bias.detach().cpu().numpy()
    np.savez_compressed(path, **arrays)


def train_all(replays, motion, *, out=None, leave_one_out=None, hidden=512, depth=3, modes=3, pre_steps=30000,
              steps=6000, seed=0, batch_size=512, kin=False, anchors='profiles', hold_out=None):
    """replays: per bag its tracks. motion: [(tracks, share), ...]. Pre-training once, then the fine-tuning."""
    import torch
    torch.manual_seed(seed)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    n_in = 28 * len(HISTORY_LAGS) + 13 + (N_KIN if kin else 0)
    net = build_network(n_in, hidden, depth, modes, device)
    motion_data = [(Frames(tracks, HISTORY_LAGS, device, kin), share) for tracks, share in motion]
    if motion_data and pre_steps:
        fit(net, motion_data, pre_steps, 1e-3, 2 * batch_size, modes, anchors)
    start = {key: value.clone() for key, value in net.state_dict().items()}

    def fine_tune(bags, path):
        net.load_state_dict(start)
        real = Frames([tr for bag in bags for tr in replays[bag]], HISTORY_LAGS, device, kin)
        data = [(real, 0.5)] + [(frames, 0.5 * share) for frames, share in motion_data] if motion_data else [(real, 1.0)]
        fit(net, data, steps, 5e-4, batch_size, modes, anchors)
        save_model(net, path, modes, bags, kin, anchors)
        print(f'{path}: trained on {sorted(bags)}, {device}', flush=True)

    if out:
        fine_tune(list(replays), out)
    else:
        os.makedirs(leave_one_out, exist_ok=True)
        for bag in (hold_out or replays):    # hold_out: only these get a model (trained on all the others)
            fine_tune([other for other in replays if other != bag], os.path.join(leave_one_out, f'{bag}.npz'))


# ═════════════════════════════════════════════════════════════════════════════
#  eval
# ═════════════════════════════════════════════════════════════════════════════

def robot_points(q, flip):
    """The control points (n, P, 3) at the arm configurations q (n, 7), as mpc_commander's, and their radii."""
    import pinocchio as pin
    from franka_experiments.utils.distance_utils import load_robot_config
    from franka_experiments.utils.human_utils import define_control_points
    from franka_experiments.utils.kinematics import (
        CBFKinematics, generate_urdf_from_xacro, load_pinocchio_model, resolve_arm_joint_ids)
    config = load_robot_config(os.path.join(HERE, '..', 'config', 'fr3_complete.yaml'))
    model, _ = load_pinocchio_model(generate_urdf_from_xacro())
    kinematics = CBFKinematics(model)
    frames = {frame.name: model.getFrameId(frame.name) for frame in model.frames if frame.name.startswith('fr3_link')}
    joints = [model.joints[j].idx_q for j in resolve_arm_joint_ids(model)]
    q_full = pin.neutral(model)
    points = []
    for q_k in q:
        q_full[joints] = q_k
        pin.framesForwardKinematics(model, kinematics.data, q_full)
        transforms = {name: (kinematics.data.oMf[f].rotation.copy(), kinematics.data.oMf[f].translation.copy()) for name, f in frames.items()}
        control_points = define_control_points(transforms, config['robot'], config['distance'])
        points.append([cp['position'] for cp in control_points])
    return np.array(points) * flip, np.array([cp['radius'] for cp in control_points])


def track_sigmas(track):
    """(n, T) the Kalman forecast's σ(τ) at each frame, as the node computes it."""
    P_pp, P_vv, P_pv = (track['cov'][:, i] for i in range(3))
    return np.stack([sigma_along_horizon(P_pp[i], P_pv[i], P_vv[i], track['valid'][i], TAU_GRID) for i in range(len(P_pp))])


def run_forecaster(track, points, point_radii, sigmas, mode, node_cfg, model=None, n_modes=1, conformal=None):
    """The real ArmForecaster over a track: forecast (n, M, T, 4, 3), margins in force (n, T), k in force (n,)."""
    forecaster = ArmForecaster(mode, node_cfg['prediction_cap_s'], node_cfg['velocity_deadband'], n_modes, model, conformal)
    n = len(track['t'])
    forecasts, margins = [], []
    for i, frame in enumerate(zip(track['t'], track['positions'], track['velocities'], track['valid'], track['measured'])):
        forecaster.update(*frame)
        forecast = forecaster.forecast(TAU_GRID)
        margins.append(forecaster.add_to_calibration(TAU_GRID, forecast, points[np.minimum(i + TAU_FRAMES, n - 1)], point_radii, sigmas[i]))
        forecasts.append(forecast)
    return np.stack(forecasts), np.stack(margins)


def distance_scores(forecast, track, points, point_radii, capsule_radii, d_activate):
    """(n, T) what a margin must cover against the measured keypoints: max over the near robot points of
    (closest mode's distance − true distance). NaN without a usable forecast or a near point."""
    n, T = forecast.shape[0], len(TAU_GRID)
    ends = np.array(CAPSULE_KEYPOINTS)
    scores = np.full((n, T), np.nan)
    usable = track['valid'][:, None] & track['truth_ok']
    for j, ahead in enumerate(TAU_FRAMES):
        frames = np.flatnonzero(usable[:, j].all(axis=1)[:n - ahead])
        if not len(frames):
            continue
        x = points[frames + ahead]
        predicted = points_to_capsules(x[None], point_radii, forecast[frames, :, j][:, :, ends[:, 0]].transpose(1, 0, 2, 3),
                                       forecast[frames, :, j][:, :, ends[:, 1]].transpose(1, 0, 2, 3), capsule_radii)[0].min(axis=(0, 3))
        z = track['truth'][frames, j]
        true = points_to_capsules(x, point_radii, z[:, ends[:, 0]], z[:, ends[:, 1]], capsule_radii)[0].min(axis=2)
        gap = np.where(predicted < d_activate, predicted - true, -np.inf).max(axis=1)
        scores[frames[np.isfinite(gap)], j] = gap[np.isfinite(gap)]
    return scores


def error_row(rows, label, closest=False):
    """rows: (forecast (n, M, T, 4, 3), track) per track, pooled. closest: the mode nearest to what happened
    over the whole trajectory, else the most probable (the first)."""
    errors = []
    for forecast, track in rows:
        used = track['valid'][:, None] & track['truth_ok']
        e = np.linalg.norm(forecast - track['truth'][:, None], axis=4)     # (n, M, T, 4)
        pick = (e * used[:, None]).sum(axis=(2, 3)).argmin(axis=1) if closest else np.zeros(len(e), dtype=int)
        e = e[np.arange(len(e)), pick]
        e[~used] = np.nan
        errors.append(e)
    errors = np.concatenate(errors)
    rms, mae = 100.0 * np.sqrt(np.nanmean(errors ** 2, axis=(0, 2))), 100.0 * np.nanmean(errors, axis=(0, 2))
    print(f'   {label:24s} ' + ' '.join(f'{v:5.1f}' for v in rms[list(REPORT_TAUS)]) + '  | ' + ' '.join(f'{v:5.1f}' for v in mae[list(REPORT_TAUS)]))
    return dict(rms=rms.tolist(), mae=mae.tolist())


def margin_table(rows, label):
    """rows: (scores (n, T), margins (n, T), speed (n,)) per track, pooled: misses [%] per τ, of the whole plan
    (what the calibration aims at), and the median margin [cm]."""
    score, margin, speed = (np.concatenate([row[i] for row in rows]) for i in range(3))
    known = np.isfinite(score) & np.isfinite(margin)
    miss = score > margin
    still, moving = (speed < STILL_SPEED)[:, None], (speed > MOVING_SPEED)[:, None]
    share = lambda where: 100.0 * np.nanmean(np.where(known & where, miss.astype(float), np.nan), axis=0)
    median = lambda where: 100.0 * np.nanmedian(np.where(known & where, margin, np.nan), axis=0)
    plans = known.any(axis=1)
    whole_plan = 100.0 * (miss & known).any(axis=1)[plans].mean()
    result = dict(miss=share(True), miss_still=share(still), miss_moving=share(moving), margin=median(True))
    print(f'   {label}: plans with a miss {whole_plan:.1f} %')
    for key, values in result.items():
        print(f'      {key:14s} ' + ' '.join(f'{v:5.1f}' for v in values[list(REPORT_TAUS)]))
    return dict(whole_plan=whole_plan, **{key: values.tolist() for key, values in result.items()})


def evaluate(replays, loo_dir, n_modes, args, node_cfg, capsule_radii):
    d_activate = node_cfg['d_activate']
    make_conformal = lambda: ConformalMargin(args.alpha, args.gamma, args.window, node_cfg['conformal_min_scores'], d_activate, capsule_radii)
    runs = []
    for bag, tracks in replays.items():
        print(f'{bag}: {sum(len(tr["t"]) for tr in tracks)} arm frames', flush=True)
        model = ArmForecastModel(os.path.join(loo_dir, f'{bag}.npz'))
        for track in tracks:
            points, point_radii = robot_points(track['q'], track['flip'])
            sigmas = track_sigmas(track)
            run = lambda mode, *rest: run_forecaster(track, points, point_radii, sigmas, mode, node_cfg, *rest)
            static = run('static')[0]
            cv, cv_margin = run('prediction', None, 1, make_conformal())
            learned, learned_margin = run('learned', model, n_modes, make_conformal())
            score = lambda forecast: distance_scores(forecast, track, points, point_radii, capsule_radii, d_activate)
            runs.append(dict(track=track, static=static, cv=cv, learned=learned, speed=np.linalg.norm(track['velocities'], axis=2).max(axis=1),
                             cv_margin=cv_margin, learned_margin=learned_margin, cv_score=score(cv), learned_score=score(learned),
                             sigma=node_cfg['k_sigma'] * sigmas))
    report = {}
    taus = ' '.join(f'{TAU_GRID[j]:5.2f}' for j in REPORT_TAUS)
    print(f'\nForecast error against the measured keypoints [cm]\n   {"τ [s]":24s} {taus}  | MAE')
    for key, label, closest in (('static', 'static', False), ('cv', 'constant velocity', False),
                                ('learned', 'learned, most probable', False), ('learned', f'learned, closest of {n_modes}', True)):
        report[label] = error_row([(r[key], r['track']) for r in runs], label, closest)
    print(f'\nMargin of the rows, alpha {args.alpha}, only with a robot point within d_activate: misses [%] and margin [cm]\n         {"τ [s]":12s} {taus}')
    report['sigma_cv'] = margin_table([(r['cv_score'], r['sigma'], r['speed']) for r in runs], f'fixed k = {node_cfg["k_sigma"]}, on constant velocity')
    report['sigma_learned'] = margin_table([(r['learned_score'], r['sigma'], r['speed']) for r in runs], f'fixed k = {node_cfg["k_sigma"]}, on the {n_modes} learned modes')
    report['conformal_cv'] = margin_table([(r['cv_score'], r['cv_margin'], r['speed']) for r in runs], 'calibrated k, on constant velocity')
    report['conformal_learned'] = margin_table([(r['learned_score'], r['learned_margin'], r['speed']) for r in runs], f'calibrated k, on the {n_modes} learned modes')
    if args.json:
        with open(args.json, 'w') as f:
            json.dump(dict(tau_grid=TAU_GRID.tolist(), alpha=args.alpha, gamma=args.gamma, window=args.window, **report), f, indent=1)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    train = sub.add_parser('train')
    train.add_argument('replays', nargs='+')
    train.add_argument('--pretrain', nargs='*', default=[], help='arm_forecast_data.py simulate outputs: the first gets 70 %% of the batches')
    train.add_argument('--out', help='model file, trained on all the replays')
    train.add_argument('--leave-one-out', help='folder: one model per replay, trained on the others')
    train.add_argument('--modes', type=int, default=3)
    train.add_argument('--hidden', type=int, default=512)
    train.add_argument('--depth', type=int, default=3)
    train.add_argument('--pre-steps', type=int, default=30000)
    train.add_argument('--steps', type=int, default=6000)
    train.add_argument('--seed', type=int, default=0)
    train.add_argument('--kin', action='store_true', help='append the kinematic cues (utils/arm_forecast.kin_features)')
    train.add_argument('--hold-out', nargs='*', help='with --leave-one-out: only these replays (names) get a model')
    train.add_argument('--lags', help="history frames 'stop,step' (default 30,2: 1 s every other frame)")
    train.add_argument('--anchors', choices=('profiles', 'state'), default='profiles',
                       help="the modes' anchors: profiles × current velocity, or state_anchors (start / timed stop)")
    evaluation = sub.add_parser('eval')
    evaluation.add_argument('replays', nargs='+')
    evaluation.add_argument('--leave-one-out', required=True, help='the folder train --leave-one-out wrote')
    evaluation.add_argument('--modes', type=int, default=3, help='modes kept, the most probable')
    evaluation.add_argument('--alpha', type=float, help='default: mpc.yaml')
    evaluation.add_argument('--gamma', type=float, help='default: mpc.yaml')
    evaluation.add_argument('--window', type=int, help='default: mpc.yaml')
    evaluation.add_argument('--json', default='', help='write the tables here (every τ of TAU_GRID)')
    args = ap.parse_args(argv)
    replays = {}
    for path in args.replays:
        tracks = load_replay(path)
        replays[tracks[0]['bag']] = tracks

    if args.cmd == 'train':
        if args.lags:
            global HISTORY_LAGS
            stop, step = (int(v) for v in args.lags.split(','))
            HISTORY_LAGS = tuple(range(0, stop, step))
        if bool(args.out) == bool(args.leave_one_out):
            raise SystemExit('give --out or --leave-one-out')
        shares = [0.7, 0.3] if len(args.pretrain) == 2 else [1.0 / max(len(args.pretrain), 1)] * len(args.pretrain)
        motion = [(load_motion(path), share) for path, share in zip(args.pretrain, shares)]
        train_all(replays, motion, out=args.out, leave_one_out=args.leave_one_out, hidden=args.hidden, depth=args.depth,
                  modes=args.modes, pre_steps=args.pre_steps, steps=args.steps, seed=args.seed, kin=args.kin, anchors=args.anchors,
                  hold_out=args.hold_out)
        return

    with open(os.path.join(HERE, '..', 'config', 'mpc.yaml')) as f:
        node_cfg = yaml.safe_load(f)['human']
    args.alpha = node_cfg['conformal_alpha'] if args.alpha is None else args.alpha
    args.gamma = node_cfg['conformal_gamma'] if args.gamma is None else args.gamma
    args.window = node_cfg['conformal_window'] if args.window is None else args.window
    # The arm's capsules of mpc_commander (as human_distance)
    evaluate(replays, args.leave_one_out, args.modes, args, node_cfg, np.array([0.075, 0.065, 0.075]) + 0.02)


if __name__ == '__main__':
    main()
