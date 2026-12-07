#!/usr/bin/env python3
"""Motion data for pre-training the arm forecast of scripts/arm_forecast.py.

The tracker's replays of the lab bags are few minutes: the model first learns how arms move from
public motion capture, seen through a simulation of the tracker, then is fine-tuned on the replays.

mocap     LAFAN1 (.bvh, https://github.com/ubisoft/ubisoft-laforge-animation-dataset) or CMU (.asf/.amc,
          http://mocap.cs.cmu.edu) -> one .npz per take: the two arms in metres at 30 Hz, z up,
          keypoints [L shoulder, elbow, wrist, hand, R shoulder, elbow, wrist, hand].
          Text parsers only: run it with `python3 -I`, outside the dataset's folder.
lab       The earlier lab runs in experiment_logs (15 Hz logs, recorded before the bags used for testing;
          later runs can be replays of those bags) -> the same format, upsampled to 30 Hz.
simulate  Every take through the simulated tracker -> one .npz for `arm_forecast.py train --pretrain`:
          noise and dropouts as MediaPipe's, the steady-state constant-velocity Kalman filter, the
          validity as published. Stretches with the shoulders above MAX_SHOULDER_SPEED are cut
          (nobody runs at a cobot).

USAGE
-----
    python3 -I scripts/arm_forecast_data.py mocap lafan $RAW/lafan1 $DATA/lafan1
    python3 -I scripts/arm_forecast_data.py mocap cmu $RAW/cmu/all_asfamc/subjects $DATA/cmu
    python3 scripts/arm_forecast_data.py lab /ros2_ws/experiment_logs $DATA/lab
    python3 scripts/arm_forecast_data.py simulate $DATA/lafan1 $DATA/cmu --out $DATA/mocap.npz
    python3 scripts/arm_forecast_data.py simulate $DATA/lab --out $DATA/lab.npz --seed 1
"""
import argparse
import glob
import math
import os
import re

import numpy as np

FRAME_DT = 1.0 / 30.0
MAX_AGE_FRAMES = 9              # max_state_age_s 0.3 of human_params.yaml
MAX_SHOULDER_SPEED = 1.2        # [m/s] over 0.5 s
KF_ACCEL_STD = 3.0              # [m/s²] kf_process_accel_std of human_params.yaml
LAB_LAST_DAY = '20260917'       # the first bag used for testing was recorded this day
LAB_MAX_STEP = 2.5              # [m/s] a faster jump in a log is a tracking error: the stretch ends there
HAND_LENGTH = 0.16              # [m] past the wrist along the forearm, for skeletons without a hand


def axis_rotation(axis, angle_deg):
    """Rotation matrices (..., 3, 3) about 'X', 'Y' or 'Z'."""
    angle = np.radians(angle_deg)
    c, s = np.cos(angle), np.sin(angle)
    R = np.zeros(np.shape(angle) + (3, 3))
    i = 'XYZ'.index(axis)
    j, k = (i + 1) % 3, (i + 2) % 3
    R[..., i, i] = 1.0
    R[..., j, j], R[..., k, k] = c, c
    R[..., j, k], R[..., k, j] = -s, s
    return R


# ── LAFAN1 ──

def parse_bvh(path):
    """names, parents, offsets [cm], channels per joint, motion (n, dof), frame time. End sites are joints too."""
    lines = open(path, encoding='ascii', errors='ignore').read().split('\n')
    names, parents, offsets, channels, stack = [], [], [], [], []
    i = 0
    while not lines[i].strip().startswith('MOTION'):
        tokens = lines[i].split()
        if tokens and tokens[0] in ('ROOT', 'JOINT', 'End'):
            names.append(tokens[1] if tokens[0] != 'End' else f'{names[stack[-1]]}_end')
            parents.append(stack[-1] if stack else -1)
            channels.append([])
            offsets.append(np.zeros(3))
            stack.append(len(names) - 1)
        elif tokens and tokens[0] == 'OFFSET':
            offsets[stack[-1]] = np.array([float(x) for x in tokens[1:4]])
        elif tokens and tokens[0] == 'CHANNELS':
            channels[stack[-1]] = tokens[2:]
        elif tokens and tokens[0] == '}':
            stack.pop()
        i += 1
    n_frames = int(lines[i + 1].split()[1])
    frame_time = float(lines[i + 2].split()[-1])
    motion = np.array([[float(x) for x in line.split()] for line in lines[i + 3:i + 3 + n_frames]])
    return names, parents, np.array(offsets), channels, motion, frame_time


def lafan_take(path):
    names, parents, offsets, channels, motion, frame_time = parse_bvh(path)
    if abs(frame_time - FRAME_DT) > 1e-3:
        raise ValueError(f'{path}: frame time {frame_time}')
    n = len(motion)
    R, p = [None] * len(names), [None] * len(names)
    column = 0
    for j, parent in enumerate(parents):
        rotation = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        translation = np.broadcast_to(offsets[j], (n, 3)).copy()
        for channel in channels[j]:
            values = motion[:, column]
            column += 1
            if channel.endswith('position'):
                translation[:, 'XYZ'.index(channel[0])] = values
            else:
                rotation = rotation @ axis_rotation(channel[0], values)
        R[j] = rotation if parent < 0 else R[parent] @ rotation
        p[j] = translation if parent < 0 else p[parent] + (R[parent] @ translation[..., None])[..., 0]
    index = {name: i for i, name in enumerate(names)}
    arms = np.stack([p[index[k]] for k in ('LeftArm', 'LeftForeArm', 'LeftHand', 'LeftHand', 'RightArm', 'RightForeArm',
                                           'RightHand', 'RightHand')], axis=1) * 0.01   # cm -> m
    for o in (0, 4):       # the skeleton ends at the wrist
        forearm = arms[:, o + 2] - arms[:, o + 1]
        arms[:, o + 3] += HAND_LENGTH * forearm / np.maximum(np.linalg.norm(forearm, axis=1, keepdims=True), 1e-6)
    return arms[..., [2, 0, 1]]   # y up -> z up


# ── CMU ──

def parse_asf(path):
    """length scale, per bone (direction, length, axis rotation C, dof names), parents, bones parents first."""
    text = open(path, encoding='ascii', errors='ignore').read()
    scale = float(re.search(r':units.*?length\s+([\d.]+)', text, re.S).group(1))
    bones = {}
    for block in re.findall(r'begin(.*?)end', text.split(':bonedata')[1].split(':hierarchy')[0], re.S):
        name = re.search(r'name\s+(\w+)', block).group(1)
        direction = np.array([float(x) for x in re.search(r'direction\s+(\S+)\s+(\S+)\s+(\S+)', block).groups()])
        length = float(re.search(r'length\s+(\S+)', block).group(1))
        ax, ay, az = (float(x) for x in re.search(r'axis\s+(\S+)\s+(\S+)\s+(\S+)', block).groups())
        C = axis_rotation('Z', np.array(az)) @ axis_rotation('Y', np.array(ay)) @ axis_rotation('X', np.array(ax))
        dof = re.search(r'dof\s+(.*)', block)
        bones[name] = dict(direction=direction, length=length, C=C, dof=dof.group(1).split() if dof else [])
    parents, order = {}, []
    for line in text.split(':hierarchy')[1].split('begin')[1].split('end')[0].strip().split('\n'):
        tokens = line.split()
        for child in tokens[1:]:
            parents[child] = tokens[0]
            order.append(child)
    return scale, bones, parents, order


def cmu_take(asf, path):
    scale, bones, parents, order = asf
    motion = {}
    for line in open(path, encoding='ascii', errors='ignore'):
        tokens = line.split()
        if len(tokens) > 1 and not tokens[0].startswith(('#', ':')):
            motion.setdefault(tokens[0], []).append([float(x) for x in tokens[1:]])
    motion = {bone: np.array(values) for bone, values in motion.items()}
    root = motion['root']
    n = len(root)
    G = {'root': axis_rotation('Z', root[:, 5]) @ axis_rotation('Y', root[:, 4]) @ axis_rotation('X', root[:, 3])}
    end = {'root': root[:, :3].copy()}
    for bone in order:
        info = bones[bone]
        rotation = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        if info['dof'] and bone in motion:
            values = dict(zip(info['dof'], motion[bone].T))
            for axis, dof in (('Z', 'rz'), ('Y', 'ry'), ('X', 'rx')):
                if dof in values:
                    rotation = rotation @ axis_rotation(axis, values[dof])
        G[bone] = G[parents[bone]] @ info['C'] @ rotation @ info['C'].T
        end[bone] = end[parents[bone]] + (G[bone] @ (info['direction'] * info['length']))
    arms = np.stack([end[k] for k in ('lclavicle', 'lhumerus', 'lradius', 'lhand', 'rclavicle', 'rhumerus', 'rradius', 'rhand')], axis=1)
    return (arms * (1.0 / scale) * 0.0254)[..., [2, 0, 1]]   # inches / scale, y up -> z up


def convert_mocap(args):
    os.makedirs(args.out, exist_ok=True)
    total = 0
    if args.dataset == 'lafan':
        for path in sorted(glob.glob(os.path.join(args.raw, '*.bvh'))):
            arms = lafan_take(path)
            np.savez_compressed(os.path.join(args.out, os.path.basename(path)[:-4] + '.npz'), arms=arms.astype(np.float32))
            total += len(arms)
    else:
        for subject in sorted(os.listdir(args.raw)):
            if subject in ('60', '61', '75', '87', '88', '89'):    # recorded at 60 Hz, the others at 120
                continue
            asf_files = glob.glob(os.path.join(args.raw, subject, '*.asf'))
            if not asf_files:
                continue
            asf = parse_asf(asf_files[0])
            for path in sorted(glob.glob(os.path.join(args.raw, subject, '*.amc'))):
                try:
                    arms = cmu_take(asf, path)[::4]    # 120 -> 30 Hz
                except (KeyError, ValueError, IndexError) as error:
                    print('skip', os.path.basename(path), repr(error)[:60])
                    continue
                if len(arms) >= 60:
                    np.savez_compressed(os.path.join(args.out, os.path.basename(path)[:-4] + '.npz'), arms=arms.astype(np.float32))
                    total += len(arms)
    print(f'{args.dataset}: {total} frames, {total * FRAME_DT / 60.0:.0f} min at 30 Hz')


# ── Lab runs ──

def convert_lab(args):
    import pandas as pd
    from scipy.interpolate import PchipInterpolator

    os.makedirs(args.out, exist_ok=True)
    keypoints = ('shoulder', 'elbow', 'wrist', 'hand')
    total = 0
    for path in sorted(glob.glob(os.path.join(args.logs, '*', '*human_state.csv'))):
        run = os.path.basename(os.path.dirname(path))
        if not run[:8].isdigit() or run[:8] >= LAB_LAST_DAY:
            continue
        table = pd.read_csv(path, on_bad_lines='skip', low_memory=False)
        if len(table) < 100:
            continue
        t = pd.to_numeric(table[table.columns[0]], errors='coerce').values.astype(float)
        t = t * 1e-9 if np.nanmedian(np.abs(t)) > 1e15 else t
        p = np.stack([table[[f'{k}_{a}' for a in 'xyz']].apply(pd.to_numeric, errors='coerce').values.astype(float)
                      for k in keypoints], axis=1)
        good = np.isfinite(t) & np.isfinite(p).all(axis=(1, 2)) & (np.abs(p).sum(axis=(1, 2)) > 1e-6)
        t, p = t[good], p[good]
        order = np.argsort(t)
        t, p = t[order], p[order]
        if len(t) < 30:
            continue
        dt = np.maximum(np.diff(t), 1e-3)
        cuts = np.flatnonzero((np.diff(t) > 0.3) | (np.linalg.norm(np.diff(p, axis=0), axis=2).max(axis=1) / dt > LAB_MAX_STEP)) + 1
        for number, part in enumerate(np.split(np.arange(len(t)), cuts)):
            part = part[np.r_[True, np.diff(t[part]) > 1e-4]] if len(part) > 1 else part
            if len(part) < 2 or t[part[-1]] - t[part[0]] < 3.0:
                continue
            grid = np.arange(t[part[0]], t[part[-1]], FRAME_DT)
            arm = PchipInterpolator(t[part], p[part], axis=0)(grid)
            # One arm: it stands for both, the left one seen through the mirror of the training
            np.savez_compressed(os.path.join(args.out, f'{run}_{os.path.basename(path)[:-4]}_{number}.npz'),
                                arms=np.concatenate((arm, arm), axis=1).astype(np.float32))
            total += len(arm)
    print(f'lab: {total} frames, {total * FRAME_DT / 60.0:.1f} min at 30 Hz. Runs with the same motion stay in: a bag replayed twice')


# ── The simulated tracker ──

def steady_state_gains(sigma_a, sigma_m, dt=FRAME_DT):
    """Steady-state gains of the constant-velocity Kalman filter (white acceleration)."""
    A = np.array([[1.0, dt], [0.0, 1.0]])
    G = np.array([[0.5 * dt ** 2], [dt]])
    Q = G @ G.T * sigma_a ** 2
    H = np.array([[1.0, 0.0]])
    P = np.eye(2)
    for _ in range(500):
        P = A @ P @ A.T + Q
        K = P @ H.T / (H @ P @ H.T + sigma_m ** 2)
        P = (np.eye(2) - K @ H) @ P
    return float(K[0, 0]), float(K[1, 0])


def simulate_tracker(clean, rng):
    """The published state (p, v, valid) from clean keypoints (n, 8, 3): MediaPipe-like noise (white plus
    slow, sizes as measured on the bags), dropouts, the filter; past max_state_age_s a keypoint is not
    valid and its filter starts over, as the tracker's."""
    n = len(clean)
    white = rng.normal(0.0, rng.uniform(0.2, 0.6) * 0.01, clean.shape)
    drive = rng.normal(0.0, rng.uniform(0.5, 1.5) * 0.01 * math.sqrt(1.0 - 0.95 ** 2), clean.shape)
    slow = np.zeros_like(clean)
    for i in range(1, n):
        slow[i] = 0.95 * slow[i - 1] + drive[i]
    z = clean + white + slow
    measured = np.ones((n, 8), dtype=bool)
    for k in range(8):                   # dropouts per keypoint, about 10 % of the frames
        i = int(rng.integers(0, 150))
        while i < n:
            length = int(rng.exponential(12)) + 1
            measured[i:i + length, k] = False
            i += length + int(rng.exponential(120)) + 1
    if rng.random() < 0.3:               # an arm lost for a while
        k = int(rng.integers(0, 2)) * 4
        i = int(rng.integers(0, max(n - 60, 1)))
        measured[i:i + int(rng.integers(15, 90)), k:k + 4] = False
    alpha, beta = steady_state_gains(KF_ACCEL_STD, rng.uniform(0.015, 0.03))
    p, v, published = np.zeros_like(clean), np.zeros_like(clean), np.zeros_like(measured)
    x, u = z[0].copy(), np.zeros((8, 3))
    age = np.full(8, MAX_AGE_FRAMES + 1)
    for i in range(n):
        x = x + FRAME_DT * u
        restart = measured[i] & (age > MAX_AGE_FRAMES)
        update = measured[i] & ~restart
        r = z[i] - x
        x[update] += alpha * r[update]
        u[update] += beta * r[update]
        x[restart], u[restart] = z[i][restart], 0.0
        age = np.where(measured[i], 0, age + 1)
        published[i] = age <= MAX_AGE_FRAMES
        p[i], v[i] = x, u
    return p, v, published


def simulate(args):
    rng = np.random.default_rng(args.seed)
    files = sorted(path for folder in args.takes for path in glob.glob(os.path.join(folder, '*.npz')))
    lengths, positions, velocities, valids, cleans = [], [], [], [], []
    for path in files:
        arms = np.load(path)['arms'].astype(np.float64)
        speed = np.linalg.norm(np.diff(arms[:, [0, 4]], axis=0), axis=2).max(axis=1) / FRAME_DT
        slow = np.convolve(speed, np.ones(15) / 15.0, mode='same') < MAX_SHOULDER_SPEED
        edges = np.flatnonzero(np.diff(np.r_[0, slow.astype(int), 0]))
        for a, b in zip(edges[::2], edges[1::2]):
            if b - a < 60:           # at least 2 s
                continue
            p, v, valid = simulate_tracker(arms[a:b], rng)
            lengths.append(b - a)
            positions.append(p.astype(np.float32))
            velocities.append(v.astype(np.float32))
            valids.append(valid)
            cleans.append(arms[a:b].astype(np.float32))
    np.savez(args.out, n=np.array(lengths), p=np.concatenate(positions), v=np.concatenate(velocities),
             valid=np.concatenate(valids), clean=np.concatenate(cleans))
    print(f'{args.out}: {len(lengths)} stretches, {sum(lengths)} frames, {sum(lengths) * FRAME_DT / 60.0:.0f} min')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    mocap = sub.add_parser('mocap')
    mocap.add_argument('dataset', choices=('lafan', 'cmu'))
    mocap.add_argument('raw')
    mocap.add_argument('out')
    lab = sub.add_parser('lab')
    lab.add_argument('logs')
    lab.add_argument('out')
    simulation = sub.add_parser('simulate')
    simulation.add_argument('takes', nargs='+', help='folders of .npz takes')
    simulation.add_argument('--out', required=True)
    simulation.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    {'mocap': convert_mocap, 'lab': convert_lab, 'simulate': simulate}[args.cmd](args)


if __name__ == '__main__':
    main()
