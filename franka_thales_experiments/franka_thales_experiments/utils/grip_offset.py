"""Where the object is in the hand (8/11, the user: "you take the object always in the same spot of the hand: go there at once, the D405 then
refines it, one blended motion, not two separate adjustments").

The offset object - palm, horizontal, in the frame of the hand's direction from the robot base (radial: towards the person; tangential: sideways),
so that what is learnt on one offer carries over to the next one wherever the hand is. A Kalman filter with a random-walk model:
- start of every hold: the mean and spread of the offsets learnt at the end of the previous holds of the session (default: 6 cm towards the base);
- each D405 object near the palm: one measurement, its noise grows with the palm speed (two cameras, two delays: at 0.8 m/s 10 cm apart);
- a measurement far from the prediction (Mahalanobis > gate) is not used; several in a row mean the palm estimate itself moved along the hand:
  the covariance is opened so the next ones are taken;
- the offset given to the motion moves at most max_rate m/s: whatever the filter does, the arm sees one smooth target.
"""
import numpy as np


def hand_frame(palm_xy):
    r = np.asarray(palm_xy, float)
    r = r / max(float(np.linalg.norm(r)), 1e-6)
    return np.array([[r[0], r[1]], [-r[1], r[0]]])  # rows: radial, tangential


class GripOffset:
    def __init__(self, prior=(-0.06, 0.0), prior_sd=0.04, q=0.01, r0=0.012, r_speed=0.12, gate=3.0, reopen_n=4, max_rate=0.08, keep=5):
        self.prior0 = np.asarray(prior, float)
        self.prior_sd, self.q, self.r0, self.r_speed, self.gate, self.reopen_n, self.max_rate, self.keep = prior_sd, q, r0, r_speed, gate, reopen_n, max_rate, keep
        self.learnt = []
        self.reset()

    def prior(self):
        if not self.learnt:
            return self.prior0.copy(), self.prior_sd
        L = np.array(self.learnt)
        return L.mean(axis=0), max(0.015, float(np.sqrt(np.mean(np.var(L, axis=0)) + 0.01 ** 2))) if len(L) > 1 else 0.025

    def reset(self):
        """A new hold: start from what this session has learnt."""
        m, sd = self.prior()
        self.x, self.P, self.out, self.t, self.bad, self.n = m.copy(), np.eye(2) * sd ** 2, m.copy(), None, 0, 0

    def predict(self, t):
        if self.t is not None:
            dt = float(np.clip(t - self.t, 0.0, 0.5))
            self.P = self.P + np.eye(2) * (self.q ** 2) * dt
        self.t = t

    def update(self, t, palm_xy, obj_xy, palm_speed):
        """One D405 object (base frame, xy) with the palm of the same moment. Returns True if used."""
        self.predict(t)
        Rh = hand_frame(palm_xy)
        z = Rh @ (np.asarray(obj_xy, float) - np.asarray(palm_xy, float))
        r = self.r0 + self.r_speed * float(palm_speed)
        S = self.P + np.eye(2) * r ** 2
        e = z - self.x
        d2 = float(e @ np.linalg.solve(S, e))
        if d2 > self.gate ** 2:
            self.bad += 1
            if self.bad >= self.reopen_n:  # the same new place again and again: the palm estimate moved along the hand, take it
                self.P = self.P + np.eye(2) * 0.03 ** 2
                self.bad = 0
            return False
        self.bad = 0
        K = self.P @ np.linalg.inv(S)
        self.x = self.x + K @ e
        self.P = (np.eye(2) - K) @ self.P
        self.n += 1
        return True

    def offset(self, t, palm_xy):
        """The offset for the motion (base frame, xy), rate limited."""
        if self.t is None:
            self.t = t
        dt = float(np.clip(t - getattr(self, '_ot', t), 0.0, 0.1))
        self._ot = t
        step = self.x - self.out
        n = float(np.linalg.norm(step))
        lim = self.max_rate * dt
        self.out = self.out + (step if n <= lim else step * lim / n)
        return hand_frame(palm_xy).T @ self.out

    def end_hold(self):
        """The hold ended: keep what was learnt if the D405 measured it enough."""
        if self.n >= 10:
            self.learnt = (self.learnt + [self.x.copy()])[-self.keep:]
