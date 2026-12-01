#!/usr/bin/env python3
"""The real hand of a lab run from its tracker palm (14/11/2026): the grasp twins move the simulated hand along it.

The tracker palm of the bag (person.npz / hand.npz) is not the hand: it has the tracker's errors (jumps when it switches or loses the
hand, 6-8 mm of jitter per frame) and arrives ~65 ms late (camera + RTMW + Kalman, measured on the 13/11 bags, report_follow_componenti).
Played as the hand itself, the simulated hand teleports (10-50 mm rms above 3 Hz on the 8 replayed runs). Here:
  1. outliers: the samples more than 3 cm from the 0.5 s running median (tracker jumps: up to 14 single-frame jumps over 5 cm and
     'speeds' of 4.8 m/s in the attempt windows of 13/11) are dropped and interpolated, twice (the second pass on the cleaned track)
  2. tracker jitter: zero-phase 2nd-order Butterworth at 3 Hz (a hand offering an object moves below ~2 Hz; Flash & Hogan 1985,
     the minimum-jerk reaches of 0.5-1 s have their energy below 2 Hz)
  3. latency: the real hand is 65 ms ahead of its tracker palm
Orientation (normal, longitudinal) the same way, renormalised.  python3 true_hand.py <hand.npz> <out.npz> [latency_s]"""
import sys
import numpy as np
from scipy.signal import butter, filtfilt


def hampel(x, k, n_sig=3.0):
    y = x.copy()
    for j in range(x.shape[1]):
        c = x[:, j]
        pad = np.pad(c, (k, k), mode='edge')
        win = np.lib.stride_tricks.sliding_window_view(pad, 2 * k + 1)
        med = np.median(win, axis=1)
        mad = 1.4826 * np.median(np.abs(win - med[:, None]), axis=1)
        bad = np.abs(c - med) > n_sig * np.maximum(mad, 1e-3)
        y[bad, j] = med[bad]
    return y


def drop_jumps(t, P, k, tol=0.03):
    Q = P.copy()
    for _ in range(2):
        pad = np.pad(Q, ((k, k), (0, 0)), mode='edge')
        med = np.median(np.lib.stride_tricks.sliding_window_view(pad, 2 * k + 1, axis=0), axis=2)
        bad = np.linalg.norm(Q - med, axis=1) > tol
        if bad.all() or not bad.any():
            break
        good = ~bad
        Q = np.column_stack([np.interp(t, t[good], Q[good, j]) for j in range(Q.shape[1])])
    return Q


def true_hand(t, P, lat=0.065, fc=3.0, tol=0.03):
    dt = float(np.median(np.diff(t)))
    k = max(1, int(round(0.25 / dt)))
    Q = drop_jumps(t, P, k, tol) if tol else P
    b, a = butter(2, fc / (0.5 / dt))
    Q = filtfilt(b, a, Q, axis=0)
    # ahead by the latency: the value of t + lat at t
    return np.column_stack([np.interp(t + lat, t, Q[:, j]) for j in range(Q.shape[1])])


if __name__ == '__main__':
    z = dict(np.load(sys.argv[1]))
    lat = float(sys.argv[3]) if len(sys.argv) > 3 else 0.065
    t = z['t']
    P0 = z['p']
    z['p'] = true_hand(t, P0, lat)
    for key in ('n', 'l'):
        if key in z:
            v = true_hand(t, z[key], lat, fc=2.0, tol=0.5)
            z[key] = v / np.linalg.norm(v, axis=1, keepdims=True)
    z['p_tracker'] = P0
    np.savez(sys.argv[2], **z)
    hf = P0 - true_hand(t, P0, 0.0)
    print(f'{sys.argv[1]}: {len(t)} samples, tracker minus hand rms {1000 * np.sqrt((hf ** 2).sum(1).mean()):.1f} mm')
