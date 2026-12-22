"""One grasp chosen early and kept (8/11, the user: "publish the grasps during the whole motion, decide early how to get to the grasp and get there
that way: when I see the arm going for the object I hold it still and wait, so the grasp of before is still good"; "turn the gripper only when a
grasp is feasible").

The grasp node gives one pose per D405 frame. Here:
- commit: n_commit poses within window_s that agree (heading within agree_deg, the claws being symmetric; pad within agree_m relative to the
  object/palm) -> their medoid is the grasp, from then on the arm turns towards it while it approaches (one motion, not a turn at the end);
- keep: poses that agree with it refine it slowly (alpha); the pad is kept relative to the palm, so it moves with the hand;
- switch: n_commit poses in window_s that agree with each other and not with it (another object, the hand turned): the new one;
- drop: no agreeing pose for keep_s.
Without a committed grasp the gripper does not turn.
"""
import numpy as np
from scipy.spatial.transform import Rotation

FLIP = np.diag([-1.0, -1.0, 1.0])


def heading_err(Ra, Rb):
    """Angle between two tool orientations, the claws being symmetric (rotation of pi about the tool z)."""
    return min(Rotation.from_matrix(Ra.T @ Rb).magnitude(), Rotation.from_matrix(Ra.T @ Rb @ FLIP).magnitude())


def heading_errs(Ra, Rb):
    """heading_err of every pair, vectorised: Ra (n,3,3), Rb (m,3,3) -> (n,m) [rad]. 30/11 lab: the medoid of a 30-45 pose switch
    group with heading_err (two scipy Rotations, 50 us) held the follow's control thread 90-127 ms, the target jumping after it."""
    tr = np.einsum('aij,bij->ab', Ra, Rb)                                          # trace(Ra^T Rb)
    tr_flip = tr - 2.0 * np.einsum('aik,bik->ab', Ra[:, :, :2], Rb[:, :, :2])      # trace(Ra^T Rb FLIP)
    return np.arccos(np.clip((np.maximum(tr, tr_flip) - 1.0) / 2.0, -1.0, 1.0))


def align_flip(R_ref, R):
    return R @ FLIP if np.trace(R_ref.T @ (R @ FLIP)) > np.trace(R_ref.T @ R) else R


class GraspCommit:
    def __init__(self, n_commit=5, window_s=1.0, agree_deg=20.0, agree_m=0.03, alpha=0.1, keep_s=3.0, n_switch=15, hold_s=0.0,
                 abs_pad=False, abs_pad_s=0.5, switch_pad_m=0.0, switch_pad_after=0, max_turns=0):
        # 21/12 (the user: "at most 2 turns: it starts one way and at most turns the other way once"; twin, 238 offers: joint 7 turned
        # back more than twice before the descent in 92, up to 7 times): max_turns headings per grasp attempt (the first + the
        # corrections, also after a drop); then only poses with the heading held count. 0 = off
        self.max_turns = max_turns
        # 12/12/2026 (twin RF: 8 of the 11 time-outs had ONE rules decision and 2-7 'grasp switch'; the pads of the switches 1-5 cm apart
        # with the same heading: the commit keeps the pad as an offset from the D455 palm, 2-4 cm of noise, while the rules' grasps follow
        # the object): abs_pad: the committed grasp changes only with its heading; its pad is the median of the last abs_pad_s of the
        # poses with that heading, in the base frame (the grasp node already moves them with the object); without poses, palm + offset
        self.switch_pad_m = switch_pad_m if abs_pad else 0.0
        self.switch_pad_after = switch_pad_after
        self.abs_pad, self.abs_pad_s, self.pads = abs_pad, abs_pad_s, []
        # 25/11 lab (112137, the user: "it looked for a grasp for 40 s though the grasps on the image were there and similar"): the grasp
        # node gives ~55 poses/s now (30 on 8/11) from several families (tilt 0-45 deg, headings 20-50 deg apart); 15 of another family
        # took 0.27 s and the committed grasp switched 39 times in 67 s, the wrist restarting its turn each time, never descending.
        # hold_s: no switch while the committed grasp itself was seen in the last hold_s; a switch to the same heading (another pad
        # point) keeps the commit time (the wrist is already turned)
        self.hold_s, self.keep_t = hold_s, -1e9
        self.n_switch = n_switch  # 8/11: switching needs more than committing (30 poses/s: 5 different ones came in 0.17 s, 11-17 switches per bag)
        self.n, self.win, self.agree, self.agree_m, self.alpha, self.keep_s = n_commit, window_s, np.radians(agree_deg), agree_m, alpha, keep_s
        self.reset()

    def reset(self):
        self.buf, self.R, self.rel, self.t, self.t_commit, self.keep_t = [], None, None, -1e9, None, -1e9
        self.pads = []
        self.switches, self.turns, self.R_held = 0, 0, None
        self.valid_until, self.tracked_rel = np.inf, None

    def _agree(self, a, b):
        return heading_err(a[1], b[1]) <= self.agree and (self.abs_pad or float(np.linalg.norm(a[2] - b[2])) <= self.agree_m)

    def _agreeing(self, xs, g):
        """The poses of xs that agree with g (heading and pad), in one numpy call."""
        if not xs:
            return []
        h = heading_errs(np.array([x[1] for x in xs]), g[1][None])[:, 0]
        d = np.linalg.norm(np.array([x[2] for x in xs]) - g[2], axis=1)
        return [x for x, ok in zip(xs, (h <= self.agree) & ((d <= self.agree_m) | self.abs_pad)) if ok]   # 12/12 abs_pad: heading only

    def add(self, t, p, R, palm):
        """A grasp (pad point p, orientation R, base frame) with the palm of the moment. Returns 'commit', 'switch', 'keep' or None."""
        g = (t, np.asarray(R, float), np.asarray(p, float) - np.asarray(palm, float))
        if (self.max_turns > 0 and self.turns >= self.max_turns and self.R_held is not None
                and heading_err(self.R_held, g[1]) > self.agree):
            return None
        if self.switch_pad_m > 0.0:
            g += (np.array(p, float),)
        self.buf = [x for x in self.buf if t - x[0] <= self.win] + [g]
        if self.abs_pad and self.R is not None and self._agree((0, self.R, self.rel), g):
            self.pads = [x for x in self.pads if t - x[0] <= self.abs_pad_s] + [(t, np.asarray(p, float))]
        if self.R is not None and self._agree((0, self.R, self.rel), g):
            Rg = align_flip(self.R, g[1])
            self.R = (Rotation.from_matrix(self.R) * Rotation.from_rotvec(self.alpha * Rotation.from_matrix(self.R.T @ Rg).as_rotvec())).as_matrix()
            self.rel = self.rel + self.alpha * (g[2] - self.rel)
            self.t = self.keep_t = t
            return 'keep'
        # a group that agrees with the newest pose
        group = self._agreeing(self.buf, g)
        if self.R is not None and group:
            kept = {id(x) for x in self._agreeing(group, (0, self.R, self.rel))}
            group = [x for x in group if id(x) not in kept]
        if self.R is not None and t - self.keep_t < self.hold_s:
            return None
        # On a switch, similar headings can belong to distinct sides of an
        # object. Require recent, distinct frames supporting the new point.
        spatial_switch = self.R is not None and self.switch_pad_m > 0.0 and self.switches >= self.switch_pad_after
        if spatial_switch:
            group = list({x[0]: x for x in group if 0.0 <= t - x[0] <= self.abs_pad_s
                          and np.linalg.norm(x[3] - g[3]) <= self.switch_pad_m + 1e-12}.values())
        if len(group) >= (self.n if self.R is None else self.n_switch):
            Rs, rel = np.array([x[1] for x in group]), np.array([x[2] for x in group])
            cost = (heading_errs(Rs, Rs) + np.linalg.norm(rel[:, None] - rel[None], axis=2) / self.agree_m * self.agree).sum(1)
            med = group[int(np.argmin(cost))]
            was = self.R is not None
            same = was and heading_err(self.R, med[1]) <= self.agree
            self.R, self.rel, self.t = (align_flip(self.R, med[1]) if same else med[1].copy()), np.mean([x[2] for x in group], axis=0), t
            if self.R_held is None or heading_err(self.R_held, self.R) > self.agree:
                self.turns += 1
                self.R_held = self.R.copy()   # not refined after: the tolerance does not creep
            # Absolute pad samples belong to one heading. Mixing the old pad with
            # the new rotation can put the fingers several centimetres off target.
            self.switches = self.switches + 1 if was else 0
            self.pads = [(x[0], x[3]) for x in group] if spatial_switch else []
            self.t_commit = self.t_commit if same else t
            self.keep_t = t
            self.buf = []
            return 'switch' if was else 'commit'
        return None

    def current(self, now, palm):
        """(pad point, R) of the committed grasp, or None."""
        if self.R is None or now - self.t > self.keep_s:
            self.R = None
            return None
        if now > self.valid_until:
            return None
        if self.tracked_rel is not None:
            return np.asarray(palm, float) + self.tracked_rel, self.R
        if self.abs_pad:
            ps = [x[1] for x in self.pads if now - x[0] <= self.abs_pad_s]
            if len(ps) >= 3:
                return np.median(np.array(ps), axis=0), self.R
        return np.asarray(palm, float) + self.rel, self.R


# The descending pad on the D405's grasps. 1/12 (141650, first grasp): the descent went 3.6-4.2 cm beside the object. The
# committed grasp keeps the pad as an offset from the D455 palm; the object slid 2-3 cm in the hand after the commit, the palm did not move with it, and the pad pressed the edge and the
# fingers, while every D405 grasp of those frames was on the object (0.5-1.5 cm from its top centre). The pad is put back on what the
# D405 sees: the median of its latest grasps with the committed heading, near the planned pad and at its height.
def d405_pad(raw, now, R, ref, win_s=0.4, agree_rad=np.radians(20.0), max_m=0.06, max_dz=0.03, min_n=3, xyz=False):
    """raw: [(t, p (3,), R (3,3))] the D405 grasps as they came. The median pad [x, y] of those of the last win_s with the heading of R
    (claws symmetric), within max_m of ref in x y and max_dz in z; None with fewer than min_n.
    1/12 (172021 at 17:23:24: the committed pad 0.35 m high on one outlier pose, the poses around it at 0.28-0.30: the descent 6 cm over
    the object, "I missed it"): xyz=True gives the median [x, y, z], with no z gate (the ref's z may be the outlier itself)."""
    xs = [x for x in raw if now - x[0] <= win_s]
    if len(xs) < min_n:
        return None
    P = np.array([x[1] for x in xs], float)
    h = heading_errs(np.array([x[2] for x in xs], float), np.asarray(R, float)[None])[:, 0]
    ok = (h <= agree_rad) & (np.linalg.norm(P[:, :2] - ref[:2], axis=1) <= max_m)
    if not xyz:
        ok &= np.abs(P[:, 2] - ref[2]) <= max_dz
    if ok.sum() < min_n:
        return None
    if xyz:
        # 1/12 (180326, an open cup: the rim, the inner walls and the bottom all seen, the poses 7-40 cm high frame to frame): heights
        # that do not agree (interquartile range > max_dz) give no correction
        q25, q75 = np.percentile(P[ok, 2], [25, 75])
        return np.median(P[ok], axis=0) if q75 - q25 <= max_dz else None
    return np.median(P[ok, :2], axis=0)


def grip_yield(off, F, R, to_palm, v, n0, max_m, dt):
    """The closing gripper's sideways offset after dt: along the closing axis (R's y), the way the external force F on the gripper pushes,
    faster with the force (v at 10 N over n0), nothing under n0 (both fingers on the object: their forces cancel). At most max_m, half of
    it towards the giver's palm (to_palm: from the grasp point)."""
    off = np.asarray(off, float)
    if F is None:
        return off
    y = R[:, 1]
    f = float(np.asarray(F, float) @ y)
    if abs(f) <= n0:
        return off
    s = float(off @ y) + np.sign(f) * v * min(1.0, (abs(f) - n0) / 10.0) * dt
    side = 0.0 if to_palm is None else float(np.asarray(to_palm, float) @ y)
    lo, hi = (-max_m, 0.5 * max_m) if side > 0.0 else (-0.5 * max_m, max_m) if side < 0.0 else (-max_m, max_m)
    return float(np.clip(s, lo, hi)) * y
