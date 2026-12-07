"""The FR3 behind rt_torque_controller, without Gazebo: rigid-body dynamics (pinocchio) at the 1 kHz of libfranka.

One cycle (step()) is what the real chain does in 1 ms:

    read the joint state (with the noise of the real FR3)
    → rt_torque_controller's law (twin/torque_law.py) on τ_ff and q̈ of the last messages
    → libfranka: torque clipped to the rated 87 / 12 N·m, franka::limitRate (1000 N·m/s), applied one cycle later
    → the arm: M(q) q̈ + C(q, q̇) q̇ = τ − friction, gravity OFF (the firmware compensates it)
    → the firmware reflex: a joint faster than q̇_max or outside its position envelope stops the robot
      (joint_velocity_violation): the arm brakes and stays still until error_recovery()

The fidelity terms (limitRate, one-cycle delay, reflex, joint noise) are those of the MuJoCo FR3 twin of the
branch tesi_federico_urbini (grasp_sim/mujoco_world.py, 15/11 and 1/12/2026), where the joint noise was
measured on a real FR3 bag at 1 kHz (cbf_new, 12 still stretches). The model is franka_description's URDF
with the hand, its fingers locked (the same rigid bodies qddot_to_torque uses), plus the motors' reflected
inertia (ARMATURE) that the URDF lacks; viscous_friction / mass_scale add a further mismatch on purpose.
"""

from __future__ import annotations

import numpy as np
import pinocchio as pin

from franka_experiments.twin.torque_law import DEFAULTS, RtTorqueLaw

ARM_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]

# libfranka: rated joint torques (the controller sends no more) and rate_limiting.h kMaxTorqueRate
TORQUE_LIMIT = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0])
MAX_TORQUE_RATE = 1000.0 - 1e-3          # [N·m/s]
# Joint-state noise of the real FR3 (Federico, cbf_new bag, 1 kHz; joint 4 capped, its 317 µrad was the
# controller's micro-motion, not noise)
JS_Q_STD = np.array([59.8, 38.2, 84.8, 120.0, 58.1, 118.7, 10.2]) * 1e-6     # [rad]
JS_DQ_STD = np.array([1.30, 1.10, 1.47, 1.54, 1.31, 1.62, 1.52]) * 1e-3      # [rad/s]
# Motor inertia reflected at each joint (kg·m²): Franka Robotics' MJCF of the FR3 (MuJoCo Menagerie, in this
# repo as franka_sim/assets/franka_fr3/fr3.xml). The URDF has the links only: on the wrist the rotor is 10-20x the
# link, and without it rt_torque_controller's Kd with libfranka's one-cycle delay makes joint 7 unstable here.
# qddot_to_torque does not know it either (same mismatch as on the real robot). Joint friction stays out: in
# torque control the FR3 firmware compensates it, as it does gravity (an assumption to check on the robot).
ARMATURE = np.array([0.195, 0.195, 0.195, 0.195, 0.074, 0.074, 0.074])
REFLEX_BRAKE_S = 0.2                     # [s] q̇ decays as exp(−t / 0.2) after a reflex
Q_NEUTRAL = [0.0, -0.785, 0.0, -2.356, 0.0, 1.578, 0.785]   # pick_place.yaml q_home


def arm_model(urdf_xml: str, mass_scale: float = 1.0) -> pin.Model:
    """The 7-joint FR3 of the URDF: every other joint (the fingers) locked at its neutral position,
    so the hand's mass stays on link 8. Gravity off."""
    full = pin.buildModelFromXML(urdf_xml)
    lock = [jid for jid in range(1, full.njoints) if full.names[jid] not in ARM_JOINTS]
    model = pin.buildReducedModel(full, lock, pin.neutral(full)) if lock else full
    names = [model.names[jid] for jid in range(1, model.njoints)]
    if names != ARM_JOINTS:
        raise RuntimeError(f'expected the joints {ARM_JOINTS}, the URDF gives {names}')
    if mass_scale != 1.0:
        for i in range(len(model.inertias)):
            inertia = model.inertias[i]
            model.inertias[i] = pin.Inertia(inertia.mass * mass_scale, inertia.lever,
                                            inertia.inertia * mass_scale)
    model.gravity.linear[:] = 0.0
    return model


class FR3Twin:
    def __init__(self, model: pin.Model, law: RtTorqueLaw, q0=None, dt: float = 0.001, substeps: int = 2,
                 viscous_friction=None, armature=None, joint_noise: bool = True,
                 torque_rate_limit: bool = True, one_cycle_delay: bool = True, reflex: bool = True,
                 seed: int = 0):
        self.model, self.data, self.law = model, model.createData(), law
        n = model.nv
        self.dt, self.substeps = float(dt), max(1, int(substeps))
        self.friction = np.zeros(n) if viscous_friction is None else np.asarray(viscous_friction, float)
        self.armature = ARMATURE.copy() if armature is None else np.asarray(armature, float)
        self.joint_noise, self.rate_limit = bool(joint_noise), bool(torque_rate_limit)
        self.delay, self.reflex_enabled = bool(one_cycle_delay), bool(reflex)
        self.rng = np.random.default_rng(seed)
        self.qdot_max = np.asarray(DEFAULTS['qdot_max'], float)
        self.q = np.asarray(Q_NEUTRAL if q0 is None else q0, dtype=float).copy()
        self.v = np.zeros(n)
        self.tau_sent = np.zeros(n)      # what the controller sent this cycle (τ_J_d after libfranka)
        self.tau_applied = np.zeros(n)   # what acts on the joints (the previous cycle's with the delay)
        self.reflex = ''                 # '' or why the firmware stopped the robot
        self.clipped = np.zeros(n, dtype=bool)
        self.law.reset(self.q, self.v)

    def measure(self):
        """The joint state the controller and the nodes read."""
        if not self.joint_noise:
            return self.q.copy(), self.v.copy()
        return (self.q + self.rng.normal(0.0, JS_Q_STD),
                self.v + self.rng.normal(0.0, JS_DQ_STD))

    def _check_reflex(self):
        """joint_velocity_violation: past q̇_max, or outside the firmware envelope (qdot_margin 1)."""
        law = self.law
        margin, law.qdot_margin = law.qdot_margin, 1.0
        try:
            hi, lo = law.ceiling(self.q), law.floor(self.q)
        finally:
            law.qdot_margin = margin
        excess = np.maximum(np.maximum(np.abs(self.v) - self.qdot_max, self.v - hi - 1e-3), lo - 1e-3 - self.v)
        j = int(np.argmax(excess))
        if excess[j] <= 0.0:
            return ''
        why = 'qdot_max' if abs(self.v[j]) > self.qdot_max[j] else 'position envelope'
        return (f'joint_velocity_violation: fr3_joint{j + 1} at {self.v[j]:+.2f} rad/s ({why}: '
                f'{lo[j]:+.2f}..{hi[j]:+.2f} at q {self.q[j]:+.3f})')

    def error_recovery(self) -> None:
        """As franka_msgs/action/ErrorRecovery: the robot moves again, the controller restarts from here."""
        self.reflex = ''
        self.law.reset(self.q, self.v)
        self.tau_sent[:] = 0.0
        self.tau_applied[:] = 0.0

    def _acceleration(self, tau):
        if not np.any(self.armature):
            return pin.aba(self.model, self.data, self.q, self.v, tau)
        M = pin.crba(self.model, self.data, self.q)
        M = np.triu(M) + np.triu(M, 1).T + np.diag(self.armature)
        return np.linalg.solve(M, tau - pin.nonLinearEffects(self.model, self.data, self.q, self.v))

    def step(self, tau_ff, cmd_ok, qddot, accel_ok):
        """One 1 kHz cycle. Returns the measured (q, q̇) the controller used and the torque it sent."""
        q_m, v_m = self.measure()
        if self.reflex_enabled and not self.reflex:
            self.reflex = self._check_reflex()
        n = self.q.size
        if self.reflex:
            tau = np.zeros(n)
        else:
            tau = self.law.step(q_m, v_m, tau_ff if cmd_ok else np.zeros(n), cmd_ok,
                                qddot if accel_ok else np.zeros(n), accel_ok, self.dt)
            tau = np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT)
            self.clipped = np.abs(tau) >= TORQUE_LIMIT
            if self.rate_limit:
                step = MAX_TORQUE_RATE * self.dt
                tau = np.clip(tau, self.tau_sent - step, self.tau_sent + step)
        applied = self.tau_sent if self.delay else tau
        self.tau_sent = tau
        self.tau_applied = applied

        h = self.dt / self.substeps
        lo, hi = self.model.lowerPositionLimit, self.model.upperPositionLimit
        for _ in range(self.substeps):
            if self.reflex:
                # The brakes: no torque control, the joints decelerate to rest and stay there
                self.v *= np.exp(-h / REFLEX_BRAKE_S)
            else:
                self.v += self._acceleration(applied - self.friction * self.v) * h
            self.q += self.v * h
            hit = (self.q < lo) | (self.q > hi)        # mechanical stops: inelastic
            if np.any(hit):
                self.q = np.clip(self.q, lo, hi)
                self.v[hit] = 0.0
        return q_m, v_m, tau
