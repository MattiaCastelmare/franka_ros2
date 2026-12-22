"""1/12 (the user: "the observer must say approaching, retreating and whether I am in play, all of it, not the brain; take what already
works in the brain, but in the observer"): the person's interaction state, in the hand tracker's observer stage (nodes/hand_distance.py),
published on /handover/observer (in_play, in_play_reason, base_distance) next to APPROACHING / HOLD / RETREATING.

held out  the brain's own rule until 1/12 (follow/perception.update_offer, same parameters and the same One Euro on the palm): the palm
          came offer_reach_m nearer to the base within offer_reach_window_s while moving towards it, or is within offer_zone_m; drawn back
          going away faster than offer_retract_speed for offer_retract_frames updates and about to leave the zone, or slowly past the
          reach (max_dist) for offer_retract_s
in play   held out AND not out of play by the body (out_of_play below: far, not held forward, down along the body, at the face), the
          body read over hold_s (every sample out); no body seen: the held-out rule alone"""
import numpy as np

from franka_thales_experiments.utils.one_euro import OneEuroPoint3D

# Out of play by the body. 1/12 (the user: "the brain must use the observer, and the observer must be right: out of play is
# the hand farther than 75 cm from the robot, or down along the body, not held forward, or at the face - it followed my hand at my face, it must not"): whether the person's
# hand is in play, from the body (the tracker's /handover/gesture: shoulders, hips, nose) and the palm, base frame, the robot at the origin.
# Out of play, any of: the palm farther than max_base_m from the base (horizontal); less than min_fwd_m ahead of the shoulders' middle
# towards the robot; under min_h_rel of the way from the hips (0) to the shoulders (1); within min_face_m of the nose.
# On the runs of 1/12 (scripts/engagement_features.py), while the brain followed: d_base <= 0.66, fwd >= 0.35, h_rel >= 0.52, d_face >= 0.47
# (5th-95th percentiles): the thresholds leave all of it in play.


def features(palm, shoulders, hips, nose=None):
    p = np.asarray(palm, float)
    sm = (np.asarray(shoulders[:3], float) + np.asarray(shoulders[3:6], float)) / 2.0
    hm = (np.asarray(hips[:3], float) + np.asarray(hips[3:6], float)) / 2.0
    to_base = -sm[:2] / max(float(np.linalg.norm(sm[:2])), 1e-6)
    return dict(reach=float(np.linalg.norm(p[:2] - sm[:2])), d_base=float(np.linalg.norm(p[:2])), fwd=float((p[:2] - sm[:2]) @ to_base),
                h_rel=float((p[2] - hm[2]) / max(float(sm[2] - hm[2]), 0.05)),
                d_face=float(np.linalg.norm(p - np.asarray(nose, float))) if nose is not None else float('inf'))


def out_of_play(f, max_base_m=0.75, min_fwd_m=0.20, min_h_rel=0.25, min_face_m=0.25, min_reach_m=0.0):
    """The reasons the hand is out of play (empty: in play)."""
    # 22/12/2026 (lab: the person standing at 90 degrees, the arm held out sideways in front of the robot: fwd 4-20 cm, 'not held forward'
    # with the hand held out all the time): the hand min_reach_m away from the shoulders' middle, horizontally, in any direction, is held out
    # (that run: 33-55 cm held out, 22-24 cm down along the body), unless it is well behind the shoulders seen from the robot. 0 = off
    out = min_reach_m > 0.0 and f.get('reach', 0.0) >= min_reach_m and f['fwd'] > -0.10
    why = []
    if f['d_base'] > max_base_m:
        why.append('far')
    if f['fwd'] < min_fwd_m and not out:
        why.append('not held forward')
    if f['h_rel'] < min_h_rel and not out:
        why.append('down along the body')
    if f['d_face'] < min_face_m:
        why.append('at the face')
    return why


class InteractionObserver:
    def __init__(self, max_dist=0.85, offer_zone=0.75, offer_reach=0.08, offer_win=1.5, offer_back=0.2, offer_back_s=0.5,
                 offer_back_v=0.3, offer_back_lead=0.3, offer_back_min=0.08, offer_back_frames=4, palm_min_cutoff=0.8, palm_beta=1.5,
                 hold_s=0.3, limits=None, log=None):
        self.max_dist, self.zone, self.reach, self.win = max_dist, offer_zone, offer_reach, offer_win
        self.back, self.back_s, self.back_v, self.back_lead = offer_back, offer_back_s, offer_back_v, offer_back_lead
        self.back_min, self.back_frames, self.hold_s = offer_back_min, offer_back_frames, hold_s
        self.limits, self.log = dict(limits or {}), log or (lambda s: None)
        self.filt = OneEuroPoint3D(palm_min_cutoff, palm_beta, 1.0)
        self.reset()

    def reset(self):
        self.palm = self.palm_v = None
        self.t = None
        self.r_raw, self.r_hist, self.body = [], [], []
        self.offer_on, self.offer_r, self.retract_t, self.back_n = False, None, None, 0

    def update_body(self, t, shoulders, hips, nose):
        """The tracker's body of this frame (base frame): shoulders (6,), hips (6,) or None, nose (3,) or None."""
        if shoulders is not None and hips is not None and self.palm is not None:
            self.body = [b for b in self.body if t - b[0] <= self.hold_s] + [(t, out_of_play(features(self.palm, shoulders, hips, nose),
                                                                                              **self.limits))]

    def update(self, t, palm):
        """One palm (base frame) of the hand state; returns (in_play, reason, base distance)."""
        palm = np.asarray(palm, float)
        dt = 0.0 if self.t is None else t - self.t
        self.t = t
        self.palm, self.palm_v = self.filt(palm, dt)
        self._offer(t)
        r = float(np.linalg.norm(self.palm[:2]))
        if not self.offer_on:
            return False, 'not held out', r
        # the bodies of the last hold_s by their own clock (the tracker's frame time; the palm comes with the camera stamp)
        B = [b for b in self.body if self.body and self.body[-1][0] - b[0] <= self.hold_s]
        if len(B) >= 3 and all(w for _, w in B):
            return False, ', '.join(B[-1][1]), r
        return True, '', r

    def _offer(self, t):
        self.r_raw = [x for x in self.r_raw if t - x[0] <= 0.3] + [(t, float(np.linalg.norm(self.palm[:2])))]
        r = float(np.median([x[1] for x in self.r_raw]))
        self.r_hist = [x for x in self.r_hist if t - x[0] <= self.win] + [(t, r)]
        rh = self.palm[:2] / max(float(np.linalg.norm(self.palm[:2])), 1e-6)
        coming = self.palm_v is None or float(self.palm_v[:2] @ rh) < -0.05
        reached = r <= self.max_dist and max(x[1] for x in self.r_hist) - r >= self.reach and coming
        if (reached or r <= self.zone) and not self.offer_on:
            self.log(f'observer: hand held out ({100 * r:.0f} cm from the base)')
            self.offer_on, self.offer_r = True, r
        v_out = float(self.palm_v[:2] @ rh) if self.palm_v is not None else 0.0
        fast = (self.offer_on and v_out > self.back_v and r + v_out * self.back_lead > self.zone + 0.10 and r - self.offer_r > self.back_min)
        self.back_n = self.back_n + 1 if fast else 0
        if fast and self.back_n >= self.back_frames:
            self.log(f'observer: hand drawn back (going away at {v_out:.2f} m/s, {100 * r:.0f} cm from the base)')
            self.offer_on, self.offer_r, self.retract_t, self.back_n = False, None, None, 0
        if self.offer_on:
            self.offer_r = min(self.offer_r, r)
            if r > max(self.offer_r + self.back, self.zone + 0.10, self.max_dist):
                self.retract_t = self.retract_t if self.retract_t is not None else t
                if t - self.retract_t >= self.back_s:
                    self.log(f'observer: hand drawn back ({100 * (r - self.offer_r):.0f} cm)')
                    self.offer_on, self.offer_r, self.retract_t = False, None, None
            else:
                self.retract_t = None
