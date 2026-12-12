"""HOCBF row keeping the arm away from kinematic singularities.

Near a singularity ‖n̂ᵀJ‖ collapses in some directions and the obstacle rows ask for huge q̈: joint speeds blow up
while the Cartesian retreat stays modest. The velocity box can only truncate; this barrier steers the pose away.

    h = σ_min(J̃) − σ_floor

σ_min, not Yoshikawa's w = √det(J Jᵀ) (a product that stays healthy with one direction already degenerate): for the
worst direction ‖q̇‖ = ‖ẋ‖ / σ_min, so a floor on σ_min caps the joint-speed amplification. J̃ is the frame Jacobian
with its rotational rows scaled by ``rot_scale`` [m/rad] (a characteristic arm length), so all rows are in metres.

Relative degree 2, the usual HOCBF row:

    a = ∇σ,   ċ = (d∇σ/dt)ᵀ q̇,   aᵀq̈ + s ≥ −k1·(aᵀq̇) − k0·h − ċ

∇σ by forward finite differences over the joints (one Jacobian per joint per rebuild, ~0.2 ms at 50 Hz), ċ by
differencing ∇σ between rebuilds; ċ is clamped to ≤ 0 by default (``drift_relaxes=False``), so the noisiest term can
only tighten the row.

Pure numpy + Pinocchio, no ROS.
"""

from __future__ import annotations

from typing import List, Optional, Tuple

import numpy as np
import pinocchio as pin

Row = Tuple[np.ndarray, float, float, str]


class SingularityRowBuilder:
    """Builds the (at most one) singularity HOCBF row for a frame.

    Owns a PRIVATE ``pin.Data``: the finite differences evaluate perturbed configurations, which would clobber the
    shared kinematics the other rows are built from.

    Args:
        model: Pinocchio model whose ``nv`` is the arm's.
        frame_id: Frame whose Jacobian defines the barrier (the flange).
        sigma_floor: [m/rad] barrier zero, ``h = σ_min − sigma_floor``.
        horizon: [m/rad] emit a row only while ``h < horizon``.
        eps: [rad] forward-difference step for ``∇σ``.
        rot_scale: [m/rad] weight of the three rotational Jacobian rows before the SVD.
        min_leverage: drop the row when ``‖∇σ‖`` is below this.
        drift_relaxes: allow a positive (loosening) ``ċ``; default False.
        label: diagnostic row label.
    """

    def __init__(
        self,
        model,
        frame_id: int,
        *,
        sigma_floor: float = 0.05,
        horizon: float = 0.08,
        eps: float = 1e-4,
        rot_scale: float = 0.3,
        min_leverage: float = 1e-3,
        drift_relaxes: bool = False,
        label: str = 'sing:sigma_min',
    ) -> None:
        self.model = model
        self.data = model.createData()
        self.frame_id = int(frame_id)
        self.sigma_floor = float(sigma_floor)
        self.horizon = float(horizon)
        self.eps = float(eps)
        self.rot_scale = float(rot_scale)
        self.min_leverage = float(min_leverage)
        self.drift_relaxes = bool(drift_relaxes)
        self.label = label

        self.nv = int(model.nv)
        # Row weighting applied before the SVD: translation rows as-is,
        # rotation rows scaled to metres. Precomputed once.
        self._w = np.ones(6)
        self._w[3:] = self.rot_scale

        # Last computed values — DIAGNOSTIC + the drift estimate's memory.
        self.last_sigma: float = float('nan')
        self._grad_prev: Optional[np.ndarray] = None
        self._t_prev: Optional[float] = None

    # ── Barrier value ───────────────────────────────────────────────────────

    def sigma(self, q: np.ndarray) -> float:
        """Smallest singular value of the (unit-weighted) frame Jacobian at q.

        Recomputes FK + Jacobians on this object's own ``pin.Data``, so it is
        safe to call at perturbed configurations while the caller's kinematics
        snapshot stays intact.
        """
        pin.computeJointJacobians(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)
        J = pin.getFrameJacobian(
            self.model, self.data, self.frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        return float(np.linalg.svd(self._w[:, None] * J, compute_uv=False)[-1])

    # ── Gradient ────────────────────────────────────────────────────────────

    def grad_sigma(self, q: np.ndarray, sigma0: Optional[float] = None) -> np.ndarray:
        """``∇σ`` by forward finite differences (nv extra Jacobian evaluations).

        Forward rather than central: half the cost, and the truncation error is
        O(eps) on a quantity the barrier already treats conservatively (the
        horizon and the ``sigma_floor`` margin both dwarf it at eps = 1e-4).
        """
        s0 = self.sigma(q) if sigma0 is None else float(sigma0)
        g = np.empty(self.nv)
        qp = np.array(q, dtype=np.float64, copy=True)
        for j in range(self.nv):
            qj = qp[j]
            qp[j] = qj + self.eps
            g[j] = (self.sigma(qp) - s0) / self.eps
            qp[j] = qj
        return g

    # ── Row ─────────────────────────────────────────────────────────────────

    def build(self, q: np.ndarray, qdot: np.ndarray, t: float) -> List[Row]:
        """Return ``[(a, h, jdq, label)]`` or ``[]`` when the row is not needed.

        Args:
            q: (nv,) joint configuration of the snapshot.
            qdot: (nv,) joint velocity of the snapshot.
            t: [s] timestamp of this rebuild, used only to difference ``∇σ``
                for the drift term. Must be monotonic.

        Returns:
            A list with at most one row, so the caller can splice it into its
            row lists with the same ``for ... in`` shape used by the other
            builders.
        """
        sigma = self.sigma(q)
        self.last_sigma = sigma
        h = sigma - self.sigma_floor
        if not np.isfinite(h) or h >= self.horizon:
            # Far from the ill-conditioned region: the linear HOCBF would be
            # non-binding anyway and the row would only inflate n_c (and with it
            # OSQP setup() churn). Reset the drift memory so the first row after
            # a long absence does not difference against a stale gradient.
            self._grad_prev = None
            self._t_prev = None
            return []

        a = self.grad_sigma(q, sigma0=sigma)
        if not np.all(np.isfinite(a)) or float(np.linalg.norm(a)) < self.min_leverage:
            # σ_min is non-smooth where the two smallest singular values cross;
            # there the finite difference is meaningless. Dropping the row is
            # the honest response — the velocity/position box underneath is
            # unaffected.
            self._grad_prev = None
            self._t_prev = None
            return []

        # ċ = (d∇σ/dt)ᵀ q̇, differenced between rebuilds. Zero on the first row
        # of an episode (no previous gradient) — the k1 term still anticipates.
        jdq = 0.0
        if self._grad_prev is not None and self._t_prev is not None:
            dt = t - self._t_prev
            if 1e-4 < dt < 0.5:
                jdq = float(((a - self._grad_prev) / dt) @ qdot)
        if not self.drift_relaxes:
            jdq = min(jdq, 0.0)     # may only ever tighten the row
        self._grad_prev = a
        self._t_prev = float(t)

        return [(a, float(h), float(jdq), self.label)]

    def describe(self) -> str:
        return (f'{self.label}: floor={self.sigma_floor:.3f} '
                f'horizon={self.horizon:.3f} rot_scale={self.rot_scale:.2f} '
                f'eps={self.eps:.1e}')
