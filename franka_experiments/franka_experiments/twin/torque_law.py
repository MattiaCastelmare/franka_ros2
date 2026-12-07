"""The law of franka_rt_controllers/src/rt_torque_controller.cpp (update()), in Python, for torque_simulator.

Same names and formulas as the C++ (see its comments for why each term is there):

    τ = s·τ_ff + Kp·p + Kd·e
    q̇_des += q̈_safe·dt, clamped to the firmware's velocity envelope, then to q̇ ± e_max   (e = q̇_des − q̇)
    q_des += q̇_des·dt, clamped to q ± p_max                                              (p = q_des − q)
    s = smoothstep of the margin to the envelope, only where τ_ff pushes towards it (ff_fade_band)

and the two other branches: τ_ff stale (command_timeout) → HOLD on the pose captured on the edge,
q̈ stale (accel_timeout) → references realigned on the measurement, τ = s·τ_ff.

What it does NOT have, as the C++: gravity (the firmware compensates it), a torque saturation (left to
libfranka), a clip of q_des to the joint limits. The envelope is libfranka's, not franka_description's:
    q̇_ceiling = qdot_margin · min(q̇_max, max(0, −v_offset + √(2·decel·(q_ref_hi − q))))

Keep the two aligned: test/test_twin.py checks these branches on the controller's defaults.
"""

from __future__ import annotations

import numpy as np

# rt_torque_controller.cpp on_init() defaults (FR3)
DEFAULTS = {
    'd_gains': [30.0, 30.0, 30.0, 25.0, 10.0, 10.0, 5.0],
    'p_gains': [120.0, 120.0, 120.0, 100.0, 40.0, 40.0, 20.0],
    'e_max': 1.0,
    'p_max': 0.15,
    'qdot_max': [2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26],
    'q_min': [-2.9007, -1.8361, -2.9007, -3.0770, -2.8763, 0.4398, -3.0508],
    'q_max': [2.9007, 1.8361, 2.9007, -0.1169, 2.8763, 4.6216, 3.0508],
    'velocity_offset': [0.30, 0.20, 0.20, 0.30, 0.35, 0.35, 0.35],
    'velocity_q_ref_upper': [2.75010, 1.79180, 2.90650, -0.14580, 2.81010, 4.52050, 3.01960],
    'velocity_q_ref_lower': [-2.75010, -1.79180, -2.90650, -3.04810, -2.81010, 0.54092, -3.01960],
    'deceleration_limit': [6.0, 2.585, 3.5, 4.0, 17.0, 5.5, 17.0],
    'qdot_margin': 0.95,
    'ff_fade_band': 0.25,
    'command_timeout': 0.1,
    'accel_timeout': 0.1,
}


class RtTorqueLaw:
    def __init__(self, p_gains=None, d_gains=None, qdot_max=None, velocity_offset=None,
                 velocity_q_ref_upper=None, velocity_q_ref_lower=None, deceleration_limit=None,
                 e_max=None, p_max=None, qdot_margin=None, ff_fade_band=None):
        def arr(value, key):
            return np.asarray(DEFAULTS[key] if value is None else value, dtype=float)

        def num(value, key):
            return float(DEFAULTS[key] if value is None else value)

        self.kp = arr(p_gains, 'p_gains')
        self.kd = arr(d_gains, 'd_gains')
        self.qdot_max = arr(qdot_max, 'qdot_max')
        self.v_offset = arr(velocity_offset, 'velocity_offset')
        self.q_ref_hi = arr(velocity_q_ref_upper, 'velocity_q_ref_upper')
        self.q_ref_lo = arr(velocity_q_ref_lower, 'velocity_q_ref_lower')
        self.decel = arr(deceleration_limit, 'deceleration_limit')
        self.e_max = num(e_max, 'e_max')
        self.p_max = num(p_max, 'p_max')
        self.qdot_margin = num(qdot_margin, 'qdot_margin')
        self.ff_fade_band = num(ff_fade_band, 'ff_fade_band')
        n = self.kd.size
        for name in ('kp', 'qdot_max', 'v_offset', 'q_ref_hi', 'q_ref_lo', 'decel'):
            if getattr(self, name).size != n:
                raise ValueError(f'{name} must have {n} entries')
        self.q_des, self.qdot_des, self.q_hold = np.zeros(n), np.zeros(n), np.zeros(n)
        self.holding = False

    def reset(self, q, dq):
        self.q_des = np.array(q, dtype=float)
        self.qdot_des = np.array(dq, dtype=float)
        self.q_hold = np.array(q, dtype=float)
        self.holding = False

    def ceiling(self, q):
        s = 2.0 * self.decel * (self.q_ref_hi - np.asarray(q, dtype=float))
        v = -self.v_offset + np.sqrt(np.maximum(s, 0.0))
        return self.qdot_margin * np.minimum(self.qdot_max, np.maximum(0.0, v))

    def floor(self, q):
        s = 2.0 * self.decel * (np.asarray(q, dtype=float) - self.q_ref_lo)
        v = -self.v_offset + np.sqrt(np.maximum(s, 0.0))
        return -self.qdot_margin * np.minimum(self.qdot_max, np.maximum(0.0, v))

    def ff_scale(self, tau_ff, q, dq):
        tau_ff = np.asarray(tau_ff, dtype=float)
        if self.ff_fade_band <= 0.0 or self.qdot_margin <= 0.0:
            return np.ones_like(tau_ff)
        margin = np.where(tau_ff > 0.0, self.ceiling(q) - dq, dq - self.floor(q))
        x = np.clip(margin / self.ff_fade_band, 0.0, 1.0)
        return np.where(tau_ff == 0.0, 1.0, x * x * (3.0 - 2.0 * x))

    def step(self, q, dq, tau_ff, cmd_ok, qddot, accel_ok, dt):
        """One controller period: the effort command for measured q, q̇."""
        q, dq = np.asarray(q, dtype=float), np.asarray(dq, dtype=float)
        if not cmd_ok:
            if not self.holding:
                self.q_hold = q.copy()
                self.holding = True
            self.q_des, self.qdot_des = q.copy(), dq.copy()
            return self.kp * (self.q_hold - q) - self.kd * dq
        self.holding = False
        tau_ff = np.asarray(tau_ff, dtype=float)
        if accel_ok and dt > 0.0:
            self.qdot_des = self.qdot_des + np.asarray(qddot, dtype=float) * dt
            if self.qdot_margin > 0.0:
                self.qdot_des = np.minimum(self.ceiling(q), np.maximum(self.floor(q), self.qdot_des))
            e = np.clip(self.qdot_des - dq, -self.e_max, self.e_max)
            self.qdot_des = dq + e
            self.q_des = self.q_des + self.qdot_des * dt
            p = np.clip(self.q_des - q, -self.p_max, self.p_max)
            self.q_des = q + p
        else:
            self.qdot_des, self.q_des = dq.copy(), q.copy()
            e = p = np.zeros_like(q)
        return self.ff_scale(tau_ff, q, dq) * tau_ff + self.kp * p + self.kd * e
