#!/usr/bin/env python3
"""A person of the lab copied into the twin (22/12/2026, the user: "copy the movements I make here, no anatomically impossible pose").

  python3 lab_track.py <run>/bag out.npz        the recorded person -> a track at 30 Hz for the twin's person (twin_body.TwinBody)

From /handover/gesture (shoulders, hips, torso normal) and /handover/hand_tracking_raw (21 points, the palm's plane): where the person stands,
where the chest faces, the offering palm and its orientation (x wrist -> fingers, z the palm's normal, as the twin's hand frame). Zero-phase
smoothing (the replay is offline), gaps up to 0.5 s filled, the longer ones marked not valid. The joints (shoulder, elbow, wrist, trunk) are
then TwinBody's, inside its anatomical ranges (AAOS, Morrey 1981, Ryu 1991): the elbow is not recorded, it comes from the arm's IK."""
import sys

import numpy as np
from scipy.signal import butter, filtfilt
from scipy.spatial.transform import Rotation

FPS = 30.0
SHOULDER_IN_M = 0.04    # the shoulder points lie on the clothes: the joint this far behind
ARM_M, MODEL_ARM_M, MODEL_HALF_M = 0.58, 0.51, 0.175   # shoulder - wrist of the user (22/12, p95) and of twin_body.L; its half shoulder width


def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialCompressionReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    ty = {t.name: get_message(t.type) for t in r.get_all_topics_and_types() if t.name in ('/handover/gesture', '/handover/hand_tracking_raw')}
    r.set_filter(rosbag2_py.StorageFilter(topics=list(ty)))
    B, H = [], []
    while r.has_next():
        k, b, t = r.read_next()
        m, t = deserialize_message(b, ty[k]), t * 1e-9
        if k == '/handover/gesture':
            d = dict(x.split('=', 1) for x in m.data.split() if '=' in x)
            if 'shoulders' in d and 'hips' in d and 'torso_n' in d:
                B.append(np.r_[t, [float(v) for n in ('shoulders', 'hips', 'torso_n') for v in d[n].split(',')]])
        elif m.palm_plane_valid and len(m.hand_points) == 21:
            P = np.array([[p.x, p.y, p.z] for p in m.hand_points])
            n = m.palm_plane_normal
            if np.isfinite(P[[0, 5, 9, 17]]).all():
                H.append(np.r_[t, m.handedness, P[0], P[9], P[[0, 5, 9, 17]].mean(0), n.x, n.y, n.z])
    return np.array(B), np.array(H)


def smooth(s, t, X, hz, win=0.12):
    """X(t) on the times s: running median (outliers), then a zero-phase low-pass; the times farther than 0.5 s from a sample: False."""
    X = np.asarray(X, float)
    M = np.array([np.median(X[np.searchsorted(t, u - win):np.searchsorted(t, u + win) + 1], axis=0) if np.searchsorted(t, u + win) > np.searchsorted(t, u - win)
                  else np.full(X.shape[1], np.nan) for u in s])
    ok = np.isfinite(M).all(1)
    M = np.c_[[np.interp(s, s[ok], M[ok, i]) for i in range(M.shape[1])]].T
    b, a = butter(2, hz / (FPS / 2))
    i = np.clip(np.searchsorted(t, s), 1, len(t) - 1)
    return filtfilt(b, a, M, axis=0), np.minimum(np.abs(s - t[i - 1]), np.abs(s - t[i])) < 0.5


def track(B, H):
    side = 2.0 if (H[:, 1] == 2).mean() > 0.5 else 1.0
    s = np.arange(max(B[0, 0], H[0, 0]) + 0.5, min(B[-1, 0], H[-1, 0]) - 0.5, 1.0 / FPS)
    body, okb = smooth(s, B[:, 0], np.c_[B[:, 1:7], B[:, 13:16]], 1.0, 0.3)
    f = body[:, 6:8] / np.maximum(np.linalg.norm(body[:, 6:8], axis=1), 1e-6)[:, None]
    # one hand at a time (the most used one); its frame per sample, then smoothed as x and z axes
    out = {}
    for hd in (1.0, 2.0):
        h = H[H[:, 1] == hd]
        if len(h) < 60:
            continue
        x = h[:, 5:8] - h[:, 2:5]
        x /= np.maximum(np.linalg.norm(x, axis=1), 1e-6)[:, None]
        p, okh = smooth(s, h[:, 0], np.c_[h[:, 8:11], x, h[:, 11:14]], 4.0)
        ex = p[:, 3:6] / np.linalg.norm(p[:, 3:6], axis=1)[:, None]
        ez = p[:, 6:9] - (p[:, 6:9] * ex).sum(1)[:, None] * ex
        ez /= np.maximum(np.linalg.norm(ez, axis=1), 1e-6)[:, None]
        out[hd] = (p[:, :3], np.stack([ex, np.cross(ez, ex), ez], axis=2), okh)
    palm, R, okh = out[side]
    # the person stands where the model's shoulder of the offering arm is the user's, the distance to the wrist in the ratio of the two arms
    # (else a shorter arm at the user's distance is straight): the elbow bends as the user's
    left = np.c_[-f[:, 1], f[:, 0]]
    sh = body[:, 3:5] if side == 2.0 else body[:, :2]
    wrist = palm[:, :2] - 0.075 * R[:, :2, 0]
    sh = wrist + (sh - SHOULDER_IN_M * f - wrist) * MODEL_ARM_M / ARM_M
    stand = sh + (1.0 if side == 2.0 else -1.0) * MODEL_HALF_M * left
    b, a = butter(2, 0.8 / (FPS / 2))
    stand = filtfilt(b, a, stand, axis=0)
    return dict(t=s, stand=stand, facing=f, palm=palm, R=R, valid=okb & okh, side='r' if side == 2.0 else 'l')


if __name__ == '__main__':
    B, H = read(sys.argv[1])
    T = track(B, H)
    np.savez(sys.argv[2], **T)
    v = np.linalg.norm(np.diff(T['palm'], axis=0), axis=1) * FPS
    w = np.degrees(np.linalg.norm(Rotation.from_matrix(np.einsum('nji,njk->nik', T['R'][:-1], T['R'][1:])).as_rotvec(), axis=1)) * FPS
    print(f"{len(T['t'])} poses, {100 * T['valid'].mean():.0f} % valid, {T['side']} hand; stand {np.median(T['stand'], 0).round(2)}, facing "
          f"{np.degrees(np.arctan2(*np.median(T['facing'], 0)[::-1])):.0f} deg; palm speed p95 {np.percentile(v, 95):.2f} m/s, turn p95 {np.percentile(w, 95):.0f} deg/s")
