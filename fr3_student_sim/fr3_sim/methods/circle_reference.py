"""Circular position, velocity and acceleration references without ROS dependencies."""
from __future__ import annotations

import numpy as np


def _integrated_ramp(u):
    return u**3 - 0.5 * u**4


def _finite_scalar(value, name: str) -> float:
    """Reject arrays and non-finite values with a useful configuration error."""
    try:
        scalar = np.asarray(value, dtype=float)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be a finite scalar') from exc
    if scalar.ndim != 0 or not np.isfinite(scalar):
        raise ValueError(f'{name} must be a finite scalar')
    return float(scalar)


class CircleReference:
    """A vertical circle with an optional yaw about the world z axis.

    At zero yaw, the center is ``start_position + [radius, 0, 0]``. Angular
    velocity increases from zero to ``2*pi/period`` with a cubic smoothstep
    over ``ramp`` seconds. Integrating that ramp gives the phase, so position,
    velocity and acceleration remain continuous at both ramp boundaries.

    Negative times hold the starting point with zero velocity and acceleration.
    With ``ramp=0``, constant angular velocity begins immediately at ``t=0``;
    that explicit mode does not provide a smooth start.
    """

    def __init__(self, start_position, radius=0.04, period=8.0, ramp=1.0, laps=2, yaw=0.0):
        try:
            start = np.asarray(start_position, dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError('start_position must contain three finite coordinates') from exc
        if start.shape != (3,) or not np.all(np.isfinite(start)):
            raise ValueError('start_position must contain three finite coordinates')
        self.start_position = start.copy()
        self.radius = _finite_scalar(radius, 'radius')
        self.period = _finite_scalar(period, 'period')
        self.ramp = _finite_scalar(ramp, 'ramp')
        self.yaw = _finite_scalar(yaw, 'yaw')
        self._cos_yaw, self._sin_yaw = np.cos(self.yaw), np.sin(self.yaw)
        if self.radius <= 0:
            raise ValueError('radius must be positive')
        if self.period <= 0:
            raise ValueError('period must be positive')
        if self.ramp < 0:
            raise ValueError('ramp must be nonnegative')
        lap_count = _finite_scalar(laps, 'laps')
        if lap_count <= 0 or not lap_count.is_integer():
            raise ValueError('laps must be a positive integer')
        self.laps = int(lap_count)
        self._omega = 2.0 * np.pi / self.period
        with np.errstate(over='ignore', invalid='ignore'):
            self.center = self.start_position + self.radius * np.array([self._cos_yaw, self._sin_yaw, 0.0])
        if not np.isfinite(self._omega) or not np.all(np.isfinite(self.center)):
            raise ValueError('circle parameters exceed the finite numerical range')
        cruise_time = self.laps * self.period
        if cruise_time >= 0.5 * self.ramp:
            self.end_time = cruise_time + 0.5 * self.ramp
        else:
            # A long startup ramp can contain all requested revolutions.
            target = cruise_time / self.ramp
            lo, hi = 0.0, 1.0
            for _ in range(52):
                mid = 0.5 * (lo + hi)
                if _integrated_ramp(mid) < target:
                    lo = mid
                else:
                    hi = mid
            self.end_time = hi * self.ramp

    def sample(self, t):
        """Return independent ``(position, velocity, acceleration)`` arrays.

        Units are metres, metres/second and metres/second squared. Time is in
        simulation seconds; all vectors use the robot base frame.
        """
        t = _finite_scalar(t, 't')
        if t < 0 or (t == 0 and self.ramp > 0):
            return self.start_position.copy(), np.zeros(3), np.zeros(3)

        if self.ramp > 0 and t < self.ramp:
            u = t / self.ramp
            theta = self._omega * self.ramp * _integrated_ramp(u)
            speed = self._omega * (3.0 * u ** 2 - 2.0 * u ** 3)
            acceleration = self._omega / self.ramp * (6.0 * u - 6.0 * u ** 2)
        else:
            theta = self._omega * (t - 0.5 * self.ramp)
            speed, acceleration = self._omega, 0.0

        with np.errstate(over='ignore', invalid='ignore'):
            sine, cosine = np.sin(theta), np.cos(theta)
            radial = np.array([-cosine * self._cos_yaw, -cosine * self._sin_yaw, sine])
            tangent = np.array([sine * self._cos_yaw, sine * self._sin_yaw, cosine])
            p_ref = self.center + self.radius * radial
            v_ref = self.radius * speed * tangent
            a_ref = self.radius * (acceleration * tangent - speed * speed * radial)
        if not all(np.all(np.isfinite(vector)) for vector in (p_ref, v_ref, a_ref)):
            raise ValueError('reference at t exceeds the finite numerical range')
        return p_ref.copy(), v_ref.copy(), a_ref.copy()
