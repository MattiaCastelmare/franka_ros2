#!/usr/bin/env python3
"""26/11/2026 (the user: "the body and the movements of the man look the same as before: use the bags, the movements the person makes in
them, and the literature"): a library of the user's own whole-body motion from the lab runs, and a motion matcher that poses the twin's
person from it.

Build (once, in kuka-thales):  python3 motion_library.py build <frames dir with skeleton.npz> [...]
  skeleton.npz of body_keypoints.py (RTMW whole-body keypoints lifted with the D455 depth), fitted by skeleton_fit.fit (the user's bone
  lengths, smoothed without lag, anatomical limits, left / right unswapped), resampled at 15 fps; every visible frame stored in the
  PERSON's frame: origin the pelvis on the floor, y the body's forward (horizontal), z up. Joints: shoulders, elbows, wrists, palms, hips,
  knees, ankles, toes, neck base / top, head; the torso, head and palm orientations. -> sim_mujoco/human/motions/<run>.npz

Use (cell_sim.py through twin_body.TwinBody): MotionMatcher.pose(target palm in the person's frame, the reaching side) -> one library
frame, chosen as motion matching does it (Clavet, "Motion Matching", GDC 2016; Buttner & Clavet, "Motion Matching - The Road to Next
Gen Animation", Nucl.ai 2015): every 1/15 s the playback advances one frame of the current clip; every 0.3 s (or when the current
frame no longer fits) the whole library is searched for the frame whose reaching palm, palm velocity and the next 0.3 s of it best
match the twin's, with a bonus for staying on the current clip (no jump), and a crossfade of 0.25 s on a jump. The reaching arm is
then corrected by two-bone IK to put the wrist exactly where the scripted hand is, the elbow on the side the user's own elbow was
(the swivel angle from the data, not a fixed rule: the human arm's redundancy, e.g. Kim, Miller, Byl, Abrams, Rosen, IEEE TBME 2012)."""
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MOT = os.path.join(HERE, 'motions')
JOINTS = ['sh_l', 'el_l', 'wr_l', 'pa_l', 'sh_r', 'el_r', 'wr_r', 'pa_r', 'hip_l', 'kn_l', 'an_l', 'to_l', 'hip_r', 'kn_r', 'an_r', 'to_r',
          'neck0', 'neck1', 'head0', 'head1']
J = {n: i for i, n in enumerate(JOINTS)}


def _yaw_frame(fwd):
    f = np.array([fwd[0], fwd[1], 0.0])
    f /= max(np.linalg.norm(f), 1e-9)
    left = np.cross([0.0, 0.0, 1.0], f)
    return np.column_stack([left, f, [0.0, 0.0, 1.0]])   # columns: left, forward, up (world)


def build(dirs):
    sys.path[:0] = [HERE, os.path.join(HERE, '..')]
    import yaml
    from scipy.spatial.transform import Rotation
    from skeleton_fit import fit, lift_hands
    ext = lambda f: (lambda e: (Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_matrix(),
                                np.array([e['translation'][k] for k in 'xyz'])))(yaml.safe_load(open(f)))
    R0, T0 = ext('/ws/src/kuka_thales_experiments/config/camera_extrinsics.yaml')   # what body_keypoints.py lifted with
    os.makedirs(MOT, exist_ok=True)
    for arg in dirs:
        # 26/11: <dir>:<calibration of the run's day> (scripts/bag_calib.py): the D455 moved between days (floor -1.16 vs -0.79 m with
        # today's calibration); the stored 3D keypoints re-expressed with the day's camera pose
        D, cal = arg.split(':') if ':' in arg else (arg, None)
        Rc, Tc = ext(cal) if cal else (R0, T0)
        sk = np.load(f'{D}/skeleton.npz')
        meta = json.load(open(f'{D}/meta.json'))
        k3 = (sk['kp3d'] - T0) @ R0 @ Rc.T + Tc                         # base <- camera (day) of camera <- base (today)
        S = fit(sk['t'], lift_hands(sk['kp2d'], k3, sk['score'], meta['K'], Rc, Tc), sk['score'], fps=30.0)
        idx = np.arange(0, len(S['t30']), 2)                              # 15 fps
        pos = {'sh_l': S['upper_arm_l'][0], 'el_l': S['upper_arm_l'][1], 'wr_l': S['forearm_l'][1], 'pa_l': S['palm_l'][0],
               'sh_r': S['upper_arm_r'][0], 'el_r': S['upper_arm_r'][1], 'wr_r': S['forearm_r'][1], 'pa_r': S['palm_r'][0],
               'hip_l': S['thigh_l'][0], 'kn_l': S['thigh_l'][1], 'an_l': S['shin_l'][1], 'to_l': S['foot_l'][1],
               'hip_r': S['thigh_r'][0], 'kn_r': S['thigh_r'][1], 'an_r': S['shin_r'][1], 'to_r': S['foot_r'][1],
               'neck0': S['neck'][0], 'neck1': S['neck'][1], 'head0': S['head'][0], 'head1': S['head'][1]}
        P = np.stack([pos[n][idx] for n in JOINTS], 1)                    # (N, nj, 3) base frame
        vis = np.asarray(S['visible'])[idx].astype(bool)
        pel = (P[:, J['hip_l']] + P[:, J['hip_r']]) / 2
        floor = float(np.nanpercentile(np.minimum(P[:, J['an_l'], 2], P[:, J['an_r'], 2]), 10)) - 0.07
        R_t = np.asarray(S['torso_R'])[idx]
        Rl = np.stack([_yaw_frame(R[:, 1]) for R in R_t])                 # the person's frame per frame (body forward)
        # the floor under the person per frame from the fitted legs (fixed bone lengths): the ankles 7 cm over it (the feet are rarely in
        # the D455 image, the run's floor estimate differed by 15 cm between days)
        org = np.c_[pel[:, :2], np.minimum(P[:, J['an_l'], 2], P[:, J['an_r'], 2]) - 0.07]
        L = np.einsum('nji,nkj->nki', Rl, P - org[:, None, :])           # joints in the person's frame (left, forward, up)
        rel = lambda R: np.einsum('nji,njk->nik', Rl, R)                  # an orientation in the person's frame
        ok = vis & np.isfinite(L).all((1, 2))
        name = os.path.basename(os.path.normpath(D))
        np.savez_compressed(f'{MOT}/{name}.npz', L=L[ok].astype(np.float32), torso_R=rel(R_t)[ok].astype(np.float32),
                            head_R=rel(np.asarray(S['head_R'])[idx])[ok].astype(np.float32),
                            palm_R_l=rel(np.asarray(S['palm_R_l'])[idx])[ok].astype(np.float32),
                            palm_R_r=rel(np.asarray(S['palm_R_r'])[idx])[ok].astype(np.float32),
                            seg=np.cumsum(np.r_[1, np.diff(np.flatnonzero(ok)) > 1])[:].astype(np.int32),   # a new clip at each gap
                            lengths=json.dumps({k: float(v) for k, v in S['lengths'].items()}))
        print(f'{name}: {ok.sum()} frames of {len(ok)} at 15 fps ({ok.sum() / 15:.0f} s), floor {floor:.2f} m', flush=True)


class MotionMatcher:
    """The library (all motions/*.npz) and the playback state."""

    FPS, SEARCH_S, BLEND_S = 15.0, 0.3, 0.25

    def __init__(self, files=None):
        files = files or sorted(glob.glob(os.path.join(MOT, '*.npz')))
        Z = [np.load(f) for f in files]
        self.L = np.concatenate([z['L'] for z in Z]).astype(float)
        self.torso_R = np.concatenate([z['torso_R'] for z in Z]).astype(float)
        self.head_R = np.concatenate([z['head_R'] for z in Z]).astype(float)
        seg, off = [], 0
        for z in Z:
            seg.append(z['seg'] + off)
            off = seg[-1].max() + 1
        self.seg = np.concatenate(seg)
        self.n = len(self.L)
        # features per frame and per hand: the palm, its velocity (per s), the palm 0.3 s later
        nxt = np.minimum(np.arange(self.n) + int(self.SEARCH_S * self.FPS), self.n - 1)
        same = self.seg[nxt] == self.seg
        nxt = np.where(same, nxt, np.arange(self.n))
        prv = np.maximum(np.arange(self.n) - 1, 0)
        prv = np.where(self.seg[prv] == self.seg, prv, np.arange(self.n))
        self.F = {}
        for sd in 'lr':
            p = self.L[:, J[f'pa_{sd}']]
            self.F[sd] = (p, (p - p[prv]) * self.FPS, p[nxt])
        # 26/11 (the user: "my left arm goes through the robot, in front of the interaction, while I offer with the right"): in the lab the
        # other hand also re-armed the gripper or reached forward; the OTHER hand must be at rest (by the hip: not ahead of the body more
        # than 15 cm, not higher than 1.15 m, not across the body), else the frame costs that much more
        self.rest_pen = {}
        for sd in 'lr':
            o = 'r' if sd == 'l' else 'l'
            q = self.L[:, J[f'pa_{o}']]
            # 27/11: and by the side, 15-32 cm out of the pelvis' middle (a hand resting on the belly made the twin abduct the whole arm
            # sideways to keep it out of the man's wider hips: the arm raised like a wing)
            out = q[:, 0] if o == 'l' else -q[:, 0]                                                        # left = +x in the person's frame
            across = np.maximum(0.0, 0.15 - out) + np.maximum(0.0, out - 0.32)   # by the side: not on the belly, not out like a wing
            self.rest_pen[sd] = np.maximum(0.0, q[:, 1] - 0.15) + np.maximum(0.0, q[:, 2] - 1.05) + across
        self.cur, self.t_search, self.t_frame, self.blend = None, -1e9, -1e9, None
        self._swivel_model()

    def _swivel_model(self):
        """27/11 (the user: "the elbow bends backwards, follow my body's landmarks in the bags"): the elbow's swivel around the
        shoulder-wrist axis as the user holds it, as a function of where the wrist is. Every library frame of both arms in the TORSO frame
        (x outwards: the left arm mirrored), the wrist relative to the shoulder divided by the arm's length -> the elbow's direction off
        the shoulder-wrist line. A data-driven swivel model (the swivel angle of Kim, Miller, Byl, Abrams, Rosen, IEEE TBME 2012; Tolani,
        Goswami, Badler, Graphical Models 2000) instead of the elbow of the one frame the matcher picked, whose wrist is elsewhere."""
        from scipy.spatial import cKDTree
        X, E = [], []
        for sd in 'lr':
            sh, el, wr = (self.L[:, J[f'{n}_{sd}']] for n in ('sh', 'el', 'wr'))
            U = np.einsum('nji,nj->ni', self.torso_R, el - sh)
            W = np.einsum('nji,nj->ni', self.torso_R, wr - sh)
            if sd == 'l':
                U[:, 0] *= -1.0
                W[:, 0] *= -1.0
            a = np.linalg.norm(U, axis=1)
            b = np.linalg.norm(W - U, axis=1)
            d = np.linalg.norm(W, axis=1)
            u = W / np.maximum(d, 1e-9)[:, None]
            e = U - np.sum(U * u, 1, keepdims=True) * u
            ne = np.linalg.norm(e, axis=1)
            ok = (d > 0.10) & (ne > 0.02) & np.isfinite(e).all(1)   # a bent arm (a straight one has no swivel)
            X.append(W[ok] / (a + b)[ok, None])
            E.append(e[ok] / ne[ok, None])
        self.sw_X, self.sw_E = np.concatenate(X), np.concatenate(E)
        self.sw_tree = cKDTree(self.sw_X)

    def swivel(self, w):
        """The recorded elbow direction (torso frame, x outwards) for a wrist at w (torso frame, x outwards, divided by the arm's length):
        the Gaussian-weighted mean of the 32 nearest recorded wrists (sigma 0.06 arm lengths)."""
        dd, ii = self.sw_tree.query(w, k=32)
        wt = np.exp(-0.5 * (dd / 0.06) ** 2) + 1e-6
        e = (wt[:, None] * self.sw_E[ii]).sum(0)
        return e / max(np.linalg.norm(e), 1e-9)

    def query(self, now, side, target, target_vel, target_next, freeze=False):
        """The library frame for the reaching palm `target` (person's frame), its velocity and where it will be 0.3 s later. freeze: the
        current frame held (26/11, the gesture: the body stands still while only the arm moves; a body following the hand moved the
        shoulders the gesture measures the hand from, and the robot moved 0-5 cm for a 10 cm stroke)"""
        p, v, nx = self.F[side]
        if freeze and self.cur is not None:
            return self.L[self.cur].copy(), self.torso_R[self.cur], self.head_R[self.cur]
        if self.cur is not None and now - self.t_frame >= 1.0 / self.FPS:   # the playback: one frame on, inside its clip
            k = self.cur + 1
            if k < self.n and self.seg[k] == self.seg[self.cur]:
                self.cur = k
            self.t_frame = now
        if self.cur is None or now - self.t_search >= self.SEARCH_S:
            cost = (np.linalg.norm(p - target, axis=1) + 0.15 * np.linalg.norm(v - target_vel, axis=1)
                    + 0.5 * np.linalg.norm(nx - target_next, axis=1) + 3.0 * self.rest_pen[side])
            best = int(np.argmin(cost))
            keep = self.cur is not None and cost[self.cur] <= cost[best] + 0.04   # stay on the clip when it is nearly as good
            if not keep:
                if self.cur is not None:
                    self.blend = (self.L[self.cur].copy(), now)                     # crossfade from the frame left
                self.cur = best
            self.t_search = now
        Lf = self.L[self.cur].copy()
        if self.blend is not None:
            a = (now - self.blend[1]) / self.BLEND_S
            if a >= 1.0:
                self.blend = None
            else:
                a = a * a * (3 - 2 * a)
                Lf = (1 - a) * self.blend[0] + a * Lf
        return Lf, self.torso_R[self.cur], self.head_R[self.cur]


if __name__ == '__main__':
    if sys.argv[1] == 'build':
        build(sys.argv[2:])
