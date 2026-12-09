"""A synthetic sphere rendered into the depth image, to run the real perception chain with a moving obstacle (no
bag has one). Off unless constructed; the node warns at every start when it is on. Pure numpy."""

from __future__ import annotations

import numpy as np


# The sphere's front surface is rendered (what a depth camera returns), so its apparent size shrinks with range.


class InjectedSphere:
    """A sphere shuttling along a line in the camera frame (approach, recede, repeat), rendered into depth frames.

    c0: near end [m]; vel: approach velocity [m/s] (direction and speed); radius [m] (0.15 lands 30+ samples on the
    ROI grid at 1.8 m with pixel_step 10); amplitude: half-stroke [m]; period: full cycle [s]."""

    def __init__(self, c0, vel, radius=0.15, period=2.0, amplitude=0.5):
        self.c0 = np.asarray(c0, dtype=np.float64)
        self.vel = np.asarray(vel, dtype=np.float64)
        self.speed = float(np.linalg.norm(self.vel))
        self.dir = (self.vel / self.speed if self.speed > 0
                    else np.array([0.0, 0.0, -1.0]))
        self.radius = float(radius)
        self.period = float(period)
        self.amplitude = float(amplitude)
        self.t0 = None

    def _phase(self, t):
        if self.t0 is None:
            self.t0 = t
        return ((t - self.t0) % self.period) / self.period

    def centre(self, t):
        s = self._phase(t)
        tri = 2.0 * s if s < 0.5 else 2.0 * (1.0 - s)   # 0 -> 1 -> 0
        return self.c0 + self.dir * (self.amplitude * tri)

    def velocity(self, t):
        """(3,) camera-frame velocity now — the SIGNED square wave."""
        v = 2.0 * self.amplitude / self.period
        return self.dir * (v if self._phase(t) < 0.5 else -v)

    def render(self, depth, t, K):
        """Paint the sphere's front surface into ``depth`` (uint16, mm). In place.

        Written with ``np.minimum`` so the sphere OCCLUDES what is behind it and
        is itself occluded by anything in front — the same visibility rule the
        real sensor obeys, and the reason the robot arm correctly hides it when
        it passes between the two.
        """
        c = self.centre(t)
        if c[2] <= self.radius:
            return
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        # Bounding box of the projected sphere, padded by one pixel.
        ang = self.radius / c[2]
        du, dv = int(abs(fx) * ang * 1.4) + 2, int(abs(fy) * ang * 1.4) + 2
        u0 = int(cx + fx * c[0] / c[2])
        v0 = int(cy + fy * c[1] / c[2])
        H, W = depth.shape
        us = np.arange(max(0, u0 - du), min(W, u0 + du + 1))
        vs = np.arange(max(0, v0 - dv), min(H, v0 + dv + 1))
        if us.size == 0 or vs.size == 0:
            return
        uu, vv = np.meshgrid(us, vs)
        d = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, float)], -1)
        # |s*d - c|^2 = r^2  ->  (d.d)s^2 - 2(d.c)s + (c.c - r^2) = 0
        A = (d * d).sum(-1)
        B = -2.0 * (d @ c)
        C = float(c @ c) - self.radius ** 2
        disc = B * B - 4.0 * A * C
        hit = disc >= 0.0
        if not hit.any():
            return
        s = np.zeros_like(A)
        s[hit] = (-B[hit] - np.sqrt(disc[hit])) / (2.0 * A[hit])
        z_mm = (s * 1000.0).astype(depth.dtype)
        patch = depth[vs[0]:vs[-1] + 1, us[0]:us[-1] + 1]
        # depth==0 means "no return"; the sphere must overwrite those, and must
        # otherwise win only where it is nearer.
        take = hit & (s > 0) & ((patch == 0) | (z_mm < patch))
        patch[take] = z_mm[take]
