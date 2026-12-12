"""Operational-space control of the PD commanders (pick_place_qddot_commander, pentagon_qddot_commander).

OscLaw: the 6D task acceleration law ẍ = a_d + Kp·e + Kd·ė on the TCP, through an adaptive damped least-squares
pseudo-inverse, plus a null-space posture term:
    λ² = λ²_min + (λ²_max − λ²_min)·f(w),  f(w) = (1 − w/w₀)² for w < w₀ else 0,  w = √det(JJᵀ)
    J⁺ = Jᵀ(JJᵀ + λ²I)⁻¹ (solved, not inverted: A·X = J, J⁺ = Xᵀ)
    q̈ = J⁺(ẍ − J̇q̇) + (I − J⁺J)(−k_null·(q − q_home) − d_null·q̇)
ReferenceIntegrator: the joint reference (q_d, q̇_d) the commanders publish, integrated from their q̈ and kept
physical by first-order sync terms toward the measured state and by clamps:
    q̇_d += q̈·dt + k_sync_vel·(q̇ − q̇_d)·dt,  |q̇_d| ≤ dq_des_max
    q_d  += q̇_d·dt + k_sync_pos·(q − q_d)·dt,  |q_d − q| ≤ q_des_max_error

Every operation writes into preallocated buffers (one instance per channel: the measured one and the pentagon's
open-loop nominal one each have their own), with the same numpy calls as the commanders had inline.

PostureRecall (21/11/2026, from posture_recall.py): a way back for the pick & place OSC when its 6D tracking is stuck."""

from __future__ import annotations

import math
import numpy as np
from dataclasses import dataclass
import pinocchio as pin

from franka_experiments.utils.kinematics import so3_log


class OscLaw:
    def __init__(self, n, kp, kd, kp_rot, kd_rot, k_null, d_null, lambda_sq_min, lambda_sq_max, manip_thr):
        self.kp, self.kd, self.kp_rot, self.kd_rot = kp, kd, kp_rot, kd_rot
        self.k_null, self.d_null = k_null, d_null
        self.lambda_sq_min, self.lambda_sq_max, self.manip_thr = lambda_sq_min, lambda_sq_max, manip_thr
        self.lambda_sq = lambda_sq_min
        self.w = 0.0
        self.R_err = np.zeros((3, 3))
        self.e_rot = np.zeros(3)
        self.edot6 = np.zeros(6)
        self.xddot6 = np.zeros(6)
        self.tmp3 = np.zeros(3)
        self.tmp6 = np.zeros(6)
        self.JJT = np.zeros((6, 6))
        self.JJT_reg = np.zeros((6, 6))
        self.J_pinv = np.zeros((n, 6))
        self.I = np.eye(n)
        self.N = np.zeros((n, n))
        self.JpinvJ = np.zeros((n, n))
        self.qddot_task = np.zeros(n)
        self.qddot_null = np.zeros(n)
        self.null_proj = np.zeros(n)
        self.tmp_n = np.zeros(n)
        self.q_ddot = np.zeros(n)

    def rotation_error(self, R_des, R_cur) -> np.ndarray:
        """e_R = so3_log(R_des R_curᵀ) in world axes (as J's angular rows, LOCAL_WORLD_ALIGNED), sign des − cur,
        computed as −R_des so3_log(R_desᵀ R_cur): exact also for large misalignments (kinematics.so3_log)."""
        np.dot(R_des.T, R_cur, out=self.R_err)
        np.dot(R_des, so3_log(self.R_err), out=self.e_rot)
        np.negative(self.e_rot, out=self.e_rot)
        return self.e_rot

    def acceleration(self, J, dJ, q, qdot, e6, v_des, a_des, q_home) -> np.ndarray:
        """q̈ (the buffer self.q_ddot) of the 6D error e6 = [p_d − p ; e_R] (the caller's, clamped as it wants),
        the desired TCP velocity and acceleration, and the posture q_home. Sets self.w and self.lambda_sq."""
        # 6D velocity error: [v_d − J_lin·q̇ ; −J_ang·q̇]
        np.dot(J, qdot, out=self.edot6)
        np.subtract(v_des, self.edot6[:3], out=self.edot6[:3])
        np.negative(self.edot6[3:], out=self.edot6[3:])
        # Task-space acceleration: ẍ = a_d + Kp·e + Kd·ė
        self.xddot6[:3] = a_des
        np.multiply(self.kp, e6[:3], out=self.tmp3)
        self.xddot6[:3] += self.tmp3
        np.multiply(self.kd, self.edot6[:3], out=self.tmp3)
        self.xddot6[:3] += self.tmp3
        np.multiply(self.kp_rot, e6[3:], out=self.xddot6[3:])
        np.multiply(self.kd_rot, self.edot6[3:], out=self.tmp3)
        self.xddot6[3:] += self.tmp3
        # Adaptive damped least squares
        np.dot(J, J.T, out=self.JJT)
        w = math.sqrt(max(0.0, float(np.linalg.det(self.JJT))))
        f_w = (1.0 - w / self.manip_thr) ** 2 if w < self.manip_thr else 0.0
        self.lambda_sq = self.lambda_sq_min + (self.lambda_sq_max - self.lambda_sq_min) * f_w
        self.w = w
        np.copyto(self.JJT_reg, self.JJT)
        for i in range(6):
            self.JJT_reg[i, i] += self.lambda_sq
        self.J_pinv[:] = np.linalg.solve(self.JJT_reg, J).T
        # Task-space solution: q̈_task = J⁺(ẍ − J̇·q̇)
        np.dot(dJ, qdot, out=self.tmp6)
        np.subtract(self.xddot6, self.tmp6, out=self.xddot6)
        np.dot(self.J_pinv, self.xddot6, out=self.qddot_task)
        # Null-space posture: N = I − J⁺J, q̈_null = −k_null·(q − q_home) − d_null·q̇
        np.dot(self.J_pinv, J, out=self.JpinvJ)
        np.subtract(self.I, self.JpinvJ, out=self.N)
        np.subtract(q, q_home, out=self.qddot_null)
        self.qddot_null *= -self.k_null
        np.multiply(self.d_null, qdot, out=self.tmp_n)
        self.qddot_null -= self.tmp_n
        np.dot(self.N, self.qddot_null, out=self.null_proj)
        np.add(self.qddot_task, self.null_proj, out=self.q_ddot)
        return self.q_ddot


class ReferenceIntegrator:
    def __init__(self, n, k_sync_vel, k_sync_pos, dq_des_max, q_des_max_error):
        self.k_sync_vel, self.k_sync_pos = k_sync_vel, k_sync_pos
        self.dq_des_max, self.q_des_max_error = dq_des_max, q_des_max_error
        self.q_d = np.zeros(n)
        self.dq_d = np.zeros(n)
        self.sync_vel = np.zeros(n)
        self.sync_pos = np.zeros(n)
        self.q_lo = np.zeros(n)
        self.q_hi = np.zeros(n)

    def reset(self, q, qdot) -> None:
        np.copyto(self.q_d, q)
        np.copyto(self.dq_d, qdot)

    def step(self, q_ddot, q, qdot, dt) -> None:
        self.dq_d += q_ddot * dt
        np.subtract(qdot, self.dq_d, out=self.sync_vel)
        self.sync_vel *= (self.k_sync_vel * dt)
        self.dq_d += self.sync_vel
        np.clip(self.dq_d, -self.dq_des_max, self.dq_des_max, out=self.dq_d)
        self.q_d += self.dq_d * dt
        np.subtract(q, self.q_d, out=self.sync_pos)
        self.sync_pos *= (self.k_sync_pos * dt)
        self.q_d += self.sync_pos
        np.subtract(q, self.q_des_max_error, out=self.q_lo)
        np.add(q, self.q_des_max_error, out=self.q_hi)
        np.clip(self.q_d, self.q_lo, self.q_hi, out=self.q_d)

    def blend(self, q, qdot, a) -> None:
        """Soft anti-windup: the reference a share a of the way it was, 1 − a toward the measured state."""
        self.q_d *= a
        self.q_d += (1.0 - a) * q
        self.dq_d *= a
        self.dq_d += (1.0 - a) * qdot


# ── Posture recall ───────────────────────────────────────────────────────────────────────────────────────────
@dataclass
class RecallParams:
    enabled: bool = True
    e_on: float = 0.15        # [m] position error that starts the timer
    rot_on: float = 0.52      # [rad] orientation error that starts the timer (30 deg)
    t_on: float = 1.5         # [s] the error must last this long
    e_off: float = 0.06       # [m] back to the OSC below this position error ...
    rot_off: float = 0.17     # [rad] ... and this orientation error (10 deg)
    d_clear: float = 0.0      # [m] nearest obstacle (cbf_status d_min) farther than this; 0 = ignore
    blend_s: float = 0.5      # [s] weight ramp 0 <-> 1
    k_p: float = 1.5          # [1/s] joint position gain -> desired speed
    k_v: float = 4.0          # [1/s] speed tracking gain -> q̈
    v_max: float = 0.30       # [rad/s] desired joint speed cap
    refresh_m: float = 0.01   # [m] re-solve the IK when the reference moved this much


class PostureRecall:
    """Engage / disengage logic and the blend weight (no kinematics: see solve_ik)."""

    def __init__(self, params: RecallParams):
        self.p = params
        self.active = False
        self.weight = 0.0
        self._t_bad = 0.0

    def reset(self) -> None:
        self.active = False
        self.weight = 0.0
        self._t_bad = 0.0

    def update(self, dt: float, pos_err: float, rot_err: float, d_min: float = float('inf')):
        """Advance by dt; returns (weight, event) with event in {None, 'engage', 'release'}."""
        p, event = self.p, None
        if not p.enabled:
            self.reset()
            return 0.0, None
        if not self.active:
            bad = (pos_err > p.e_on or rot_err > p.rot_on) and (p.d_clear <= 0.0 or d_min > p.d_clear)
            self._t_bad = self._t_bad + dt if bad else 0.0
            if self._t_bad >= p.t_on:
                self.active, event = True, 'engage'
        elif pos_err < p.e_off and rot_err < p.rot_off:
            self.active, self._t_bad, event = False, 0.0, 'release'
        rate = dt / p.blend_s if p.blend_s > 0.0 else 1.0
        target = 1.0 if self.active else 0.0
        self.weight = float(np.clip(self.weight + np.clip(target - self.weight, -rate, rate), 0.0, 1.0))
        return self.weight, event

    def qddot(self, q, qdot, q_ref) -> np.ndarray:
        """The joint-space law toward q_ref (velocity-saturated PD)."""
        p = self.p
        qd_des = np.clip(p.k_p * (np.asarray(q_ref) - np.asarray(q)), -p.v_max, p.v_max)
        return p.k_v * (qd_des - np.asarray(qdot))


def solve_ik(model, data, frame_id: int, q_idx, q_full0, q_seed, p_des, R_des,
             q_lo=None, q_hi=None, iters: int = 100, damping: float = 1e-4,
             tol_p: float = 1e-3, tol_r: float = 5e-3, step_max: float = 0.2):
    """Damped least-squares IK of (p_des, R_des) for the frame, from q_seed.

    q_idx: the arm joints' idx_q (= idx_v for revolute joints) in the full configuration
    q_full0 (gripper joints etc. stay as given). The arm joints are clipped to [q_lo, q_hi] at
    every step. Returns (q_arm, pos_err, rot_err) of the last iterate.
    """
    q_idx = list(q_idx)
    q = np.asarray(q_seed, dtype=np.float64).copy()
    qf = np.asarray(q_full0, dtype=np.float64).copy()
    e = np.zeros(6)
    ep = er = float('inf')
    for _ in range(iters):
        qf[q_idx] = q
        pin.forwardKinematics(model, data, qf)
        pin.updateFramePlacement(model, data, frame_id)
        M = data.oMf[frame_id]
        e[:3] = p_des - M.translation
        e[3:] = pin.log3(R_des @ M.rotation.T)            # world-frame rotation error
        ep, er = float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
        if ep < tol_p and er < tol_r:
            break
        J = pin.computeFrameJacobian(model, data, qf, frame_id, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        J = J[:, q_idx]
        dq = J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), e)
        n = float(np.max(np.abs(dq)))
        if n > step_max:
            dq *= step_max / n
        q += dq
        if q_lo is not None:
            np.clip(q, q_lo, q_hi, out=q)
    return q, ep, er
