"""Gap-scheduled aggressiveness for the obstacle barrier: one ladder, four rungs.

Without it the barrier engages at d_bind = d_safe + h_unc + (k1/k0)·|ḣ|, a distance that depends on how fast the arm
happens to arrive, and several other mechanisms switch at their own unrelated distances. The ladder makes the
schedule explicit on the measured surface gap:

==========  ==============  ====================================================
zone        gap             what changes
==========  ==============  ====================================================
notice      >= d_notice     low bandwidth: engages early (larger k1/k0) and gently
active      d_active..      the shipped gains
priority    d_priority..    high bandwidth and a slack multiplier < 1 (the QP can no longer buy its way out)
hold        < d_hold        priority gains, and the task is faded into braking
==========  ==============  ====================================================

Boundaries are MULTIPLES of d_safe (``zone_r_*`` in fr3_control.yaml; :func:`ladder_from_params`), so the ladder
follows the barrier; 1.5 / 1.0 / 0.5 / 0.25 give 0.30 / 0.20 / 0.10 / 0.05 m at d_safe = 0.20.

Hold is not a freeze: the boundary lies inside the depth calibration error, so a latch would fire on noise, and a
frozen arm is the wrong answer to a limb still closing. The TASK fades to −k_brake·q̇ while every row keeps full
authority, and fades back in over ``resume_s``.

Every weight is a smoothstep (C¹) and the weights form a partition of unity, so the blended gain is a convex
combination of the rung values: a hard switch would put a Δk0·h̄ + Δk1·ḣ step into the row bound, which comes straight
out of the joints. Pure numpy.
"""

from __future__ import annotations

from typing import NamedTuple, Sequence

import numpy as np

#: Names of the four rungs, ordered from the closest to the furthest. Index
#: into every weight vector this module returns, and the string CBFDIAG prints.
ZONE_NAMES = ('hold', 'priority', 'active', 'notice')

ZONE_HOLD, ZONE_PRIORITY, ZONE_ACTIVE, ZONE_NOTICE = 0, 1, 2, 3


def smoothstep(x: float, lo: float, hi: float) -> float:
    """Hermite 3t²−2t³ ramp from 0 at ``lo`` to 1 at ``hi`` (zero slope at both ends: no jerk from a gain kink).
    ``hi <= lo`` is a step at ``lo``.
    """
    if hi <= lo:
        return 0.0 if x < lo else 1.0
    t = (float(x) - lo) / (hi - lo)
    if t <= 0.0:
        return 0.0
    if t >= 1.0:
        return 1.0
    return t * t * (3.0 - 2.0 * t)


class ZoneGains(NamedTuple):
    """What the ladder schedules at one gap."""
    k0: float          #: HOCBF position gain at this gap
    k1: float          #: HOCBF velocity gain at this gap
    slack_m: float     #: slack-column multiplier, <= 1. See ZoneLadder.
    weights: np.ndarray  #: (4,) partition of unity over ZONE_NAMES
    zone: int          #: argmax of ``weights`` — DIAGNOSTIC ONLY, never a gate


class ZoneLadder:
    """Boundaries and per-rung values; answers "what should this gap cost me".

    Args:
        d_notice / d_active / d_priority / d_hold: [m] rung boundaries on the SURFACE gap, strictly descending.
        k0 / k1: four gains each, ordered as :data:`ZONE_NAMES` (hold, priority, active, notice).
        slack_m: (4,) slack-column multipliers, same order: the row reads ``aᵀq̈ + m·s_g >= b``, so m < 1 makes a
            violation dearer (m = 0.25: 16x). Preferred over changing ρ, which would refactor the OSQP cost matrix.
        blend_m: [m] width of the band around each boundary, clamped to the narrowest rung (:attr:`blend_clamped`).
        task_priority_cut: fraction of the nominal REMOVED at full priority weight.
        resume_s: [s] climb of the task weight from 0 to 1 once the gap recovers (the fall is instant).
    """

    def __init__(
        self,
        *,
        d_notice: float = 0.30,
        d_active: float = 0.20,
        d_priority: float = 0.10,
        d_hold: float = 0.05,
        k0: Sequence[float] = (50.0, 50.0, 25.0, 12.0),
        k1: Sequence[float] = (14.0, 14.0, 10.5, 7.0),
        slack_m: Sequence[float] = (0.25, 0.5, 1.0, 1.0),
        blend_m: float = 0.04,
        task_priority_cut: float = 0.5,
        resume_s: float = 0.5,
    ) -> None:
        b = (float(d_hold), float(d_priority), float(d_active), float(d_notice))
        if not (b[0] < b[1] < b[2] < b[3]):
            raise ValueError(
                f'zone boundaries must ascend hold<priority<active<notice, got {b}')
        self.bounds = b
        self.k0 = np.asarray(k0, dtype=np.float64)
        self.k1 = np.asarray(k1, dtype=np.float64)
        self.slack_m = np.asarray(slack_m, dtype=np.float64)
        for name, arr in (('k0', self.k0), ('k1', self.k1), ('slack_m', self.slack_m)):
            if arr.shape != (4,):
                raise ValueError(f'{name} must have 4 entries (hold, priority, '
                                 f'active, notice), got {arr.shape}')
        # The bands must not overlap or the weights stop summing to one and the
        # blended gain could leave the convex hull of the rung values.
        gap_min = min(b[1] - b[0], b[2] - b[1], b[3] - b[2])
        blend = float(blend_m)
        self.blend_clamped = blend > gap_min
        self.blend_m = min(max(blend, 0.0), gap_min)
        self.task_priority_cut = float(np.clip(task_priority_cut, 0.0, 1.0))
        self.resume_s = float(max(resume_s, 0.0))
        #: Last task weight emitted, so the resume ramp has somewhere to live.
        #: Starts at 1.0 = "the task is running", which is the state a filter
        #: that has never seen an obstacle is in.
        self._task_w = 1.0

    # ── The ladder ──────────────────────────────────────────────────────────

    def weights(self, d: float) -> np.ndarray:
        """(4,) partition of unity over the rungs at surface gap ``d``, from three cumulative ramps differenced (the sum
        is exactly 1.0 for any boundary layout).
        """
        half = 0.5 * self.blend_m
        # t[j] rises through the j-th boundary: 0 below it, 1 above it.
        t = [smoothstep(d, bj - half, bj + half) for bj in self.bounds[:3]]
        w = np.empty(4, dtype=np.float64)
        w[ZONE_HOLD]     = 1.0 - t[0]
        w[ZONE_PRIORITY] = t[0] - t[1]
        w[ZONE_ACTIVE]   = t[1] - t[2]
        w[ZONE_NOTICE]   = t[2]
        # A NaN gap (no measurement) must not silently select the hold rung and
        # stop the robot. Treat it as "far away": the caller's own staleness
        # and finiteness guards are what handle a missing measurement, and this
        # module must not become a second, quieter one.
        if not np.isfinite(d):
            w[:] = 0.0
            w[ZONE_NOTICE] = 1.0
        return w

    def gains(self, d: float) -> ZoneGains:
        """Blended gains and slack multiplier at one surface gap."""
        w = self.weights(d)
        return ZoneGains(float(w @ self.k0), float(w @ self.k1),
                         float(w @ self.slack_m), w, int(np.argmax(w)))

    def gains_array(self, d: np.ndarray):
        """Vectorised :meth:`gains` for a row block: ``(k0, k1, slack_m, zone)``, each row scheduled on its OWN gap."""
        d = np.atleast_1d(np.asarray(d, dtype=np.float64))
        W = np.empty((d.size, 4), dtype=np.float64)
        for i, di in enumerate(d):
            W[i] = self.weights(float(di))
        return (W @ self.k0, W @ self.k1, W @ self.slack_m,
                np.argmax(W, axis=1).astype(np.int64))

    # ── The task switch ─────────────────────────────────────────────────────

    def task_weight(self, d: float, dt: float) -> float:
        """Fraction of the commander's q̈_nom that survives, in [0, 1]; the caller fades the rest into BRAKING (a zero
        nominal would hold the velocity and coast into the obstacle). Falls instantly, climbs at most ``1/resume_s``
        per second, so noise around a boundary becomes one decision.
        """
        w = self.weights(d)
        target = 1.0 - (self.task_priority_cut * float(w[ZONE_PRIORITY])
                        + float(w[ZONE_HOLD]))
        target = float(np.clip(target, 0.0, 1.0))
        if target <= self._task_w:
            self._task_w = target                      # tighten now
        elif self.resume_s <= 0.0:
            self._task_w = target
        else:
            step = float(max(dt, 0.0)) / self.resume_s
            self._task_w = min(target, self._task_w + step)
        return self._task_w

    def reset_task(self, w: float = 1.0) -> None:
        """Force the task weight (node restart, perception reset)."""
        self._task_w = float(np.clip(w, 0.0, 1.0))

    @property
    def task_w(self) -> float:
        """Last task weight emitted, without advancing the ramp."""
        return self._task_w

    def describe(self) -> str:
        b = self.bounds
        return (f'zones hold<{b[0]:.3f} prio<{b[1]:.3f} active<{b[2]:.3f} '
                f'notice<{b[3]:.3f} blend={self.blend_m:.3f} '
                f'k0={list(self.k0)} k1={list(self.k1)} m={list(self.slack_m)}')


def ladder_from_params(P, log=None):
    """Build a :class:`ZoneLadder` from a parameter object, or ``None`` when ``enable_zone_ladder`` is off (callers
    treat ``None`` as "no ladder", keeping flags-off builds bit-identical). One factory for the two instances: the
    50 Hz builder schedules the rows, the QP tick runs the stateful task switch. Boundaries and band are
    ``zone_r_* · d_safe``.
    """
    if not getattr(P, 'enable_zone_ladder', False):
        return None
    d_safe = float(P.d_safe)
    if d_safe <= 0.0:
        raise ValueError(f'zone ladder boundaries are multiples of d_safe, which '
                         f'must be > 0 when enable_zone_ladder is on (got {d_safe})')
    z = ZoneLadder(
        d_notice=P.zone_r_notice * d_safe, d_active=P.zone_r_active * d_safe,
        d_priority=P.zone_r_priority * d_safe, d_hold=P.zone_r_hold * d_safe,
        k0=(P.zone_k0_priority, P.zone_k0_priority, P.k0_cbf, P.zone_k0_notice),
        k1=(P.zone_k1_priority, P.zone_k1_priority, P.k1_cbf, P.zone_k1_notice),
        slack_m=(P.zone_slack_m_hold, P.zone_slack_m_priority, 1.0, 1.0),
        blend_m=P.zone_blend_r * d_safe,
        task_priority_cut=P.zone_task_priority_cut,
        resume_s=P.zone_resume_s)
    if z.blend_clamped and log is not None:
        log.warn(f'zone_blend_r={P.zone_blend_r} (x d_safe) is wider than the '
                 f'narrowest gap between zone boundaries; clamped to '
                 f'{z.blend_m:.4f} m so the blend bands stay disjoint and the '
                 f'blended gains stay a convex combination of the rung values')
    return z
