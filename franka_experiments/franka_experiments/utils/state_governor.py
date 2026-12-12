"""Task attenuation keyed on the robot's OWN state, not on the obstacle.

The zone ladder fades the task as an obstacle closes. Three states of the arm itself can make a command infeasible
with nothing near: a joint approaching its velocity envelope (the box clamps one joint and the QP dumps the demand on
the others), a collapsing σ_min of the task Jacobian, an imminent self-collision (slack-backed rows the QP can buy
its way out of while the task keeps asking). Here the answer is to stop asking: one scalar in [0, 1] multiplies the
nominal and the rest goes to ``−k_brake·q̇`` (not zero: q̈ = 0 holds the velocity and the arm coasts).

No deadlock: the velocity margin is measured in the DIRECTION OF TRAVEL (a joint parked on its envelope has full
margin; one creeping into it is braked by the fade itself), and σ_min and the self-collision gap are pushed back up
by their own rows, which the fade never touches.

Not published to the commander: freezing the phase on anything but obstacle proximity deadlocks (a reference parked
on a blocked pose never clears); the trajectory keeps running and the commander re-plans if the arm falls behind.
Pure numpy.
"""

from __future__ import annotations

from typing import NamedTuple

import numpy as np

from franka_experiments.utils.cbf_hard_limits import fr3_velocity_envelope
from franka_experiments.utils.cbf_zones import smoothstep

#: Order of the terms in :attr:`GovernorState.terms`, and the string the
#: CBFDIAG ``gov=`` field prints for the binding one.
TERM_NAMES = ('vel', 'sing', 'sc')

TERM_VEL, TERM_SING, TERM_SC = 0, 1, 2


class GovernorState(NamedTuple):
    """What the governor decided this tick."""
    w: float               #: task weight actually emitted, after the ramp
    target: float          #: weight this tick's margins asked for, before it
    binding: str           #: name of the term that set *target*, or ``'-'``
    weights: tuple         #: (3,) per-term weights, ordered as TERM_NAMES
    margins: tuple         #: (3,) raw margins, each in its own unit


class StateGovernor:
    """How much of the task survives the arm's own state.

    Args:
        qdot_band: [rad/s] headroom below the velocity envelope over which the task fades from full to zero, per
            joint in its direction of travel, worst joint wins (wider than one tick of authority, or the box acts
            first).
        sigma_floor: σ_min at which the task is fully suspended (= ``singularity_sigma_floor``).
        sigma_band: width of the σ_min fade above *sigma_floor*.
        sc_margin: [m] self-collision gap at which the task is fully suspended.
        sc_band: [m] width of the self-collision fade above *sc_margin*.
        resume_s: [s] climb back from 0 to 1 once the margins recover (the fall is instant).
        envelope_margin: fraction of the velocity envelope measured against; at or below the box's
            ``velocity_box_margin`` so the governor fades BEFORE the box clamps.
    """

    def __init__(
        self,
        *,
        qdot_band: float = 0.30,
        sigma_floor: float = 0.05,
        sigma_band: float = 0.04,
        sc_margin: float = 0.02,
        sc_band: float = 0.04,
        resume_s: float = 0.5,
        envelope_margin: float = 0.9,
    ) -> None:
        if qdot_band <= 0.0 or sigma_band <= 0.0 or sc_band <= 0.0:
            raise ValueError(
                f'governor bands must be positive, got qdot={qdot_band}, '
                f'sigma={sigma_band}, sc={sc_band}')
        self.qdot_band = float(qdot_band)
        self.sigma_floor = float(sigma_floor)
        self.sigma_band = float(sigma_band)
        self.sc_margin = float(sc_margin)
        self.sc_band = float(sc_band)
        self.resume_s = float(resume_s)
        self.envelope_margin = float(envelope_margin)
        self._w = 1.0

    # ── the three margins ────────────────────────────────────────────────

    def velocity_margin(self, q: np.ndarray, qdot: np.ndarray) -> float:
        """[rad/s] worst per-joint headroom to the envelope on the side the joint is MOVING TOWARD (a joint parked on
        a bound has no headroom that way and all of it the other way). Negative when already outside the envelope.
        """
        up, lo = fr3_velocity_envelope(np.asarray(q, dtype=float),
                                       margin=self.envelope_margin)
        qd = np.asarray(qdot, dtype=float)
        bound = np.where(qd >= 0.0, up, -lo)
        return float(np.min(bound - np.abs(qd)))

    # ── the decision ─────────────────────────────────────────────────────

    def weight(self, *, q, qdot, sigma=None, d_sc=None, dt: float = 0.0
               ) -> GovernorState:
        """Fold the three margins into one weight and advance the ramp.

        Args:
            q, qdot: joint positions [rad] and velocities [rad/s].
            sigma: σ_min of the task Jacobian, or None/NaN when the singularity rows are off (no measurement = weight
                1.0, no opinion).
            d_sc: [m] closest self-collision capsule gap, or None/inf.
            dt: [s] tick period, for the resume ramp.
        """
        m_v = self.velocity_margin(q, qdot)
        w_v = smoothstep(m_v, 0.0, self.qdot_band)

        m_s = float('inf')
        w_s = 1.0
        if sigma is not None and np.isfinite(sigma):
            m_s = float(sigma) - self.sigma_floor
            w_s = smoothstep(m_s, 0.0, self.sigma_band)

        m_c = float('inf')
        w_c = 1.0
        if d_sc is not None and np.isfinite(d_sc):
            m_c = float(d_sc) - self.sc_margin
            w_c = smoothstep(m_c, 0.0, self.sc_band)

        weights = (w_v, w_s, w_c)
        target = min(weights)
        i = int(np.argmin(weights))
        binding = TERM_NAMES[i] if target < 1.0 else '-'

        if target <= self._w:
            self._w = target                         # tighten now
        elif self.resume_s <= 0.0:
            self._w = target
        else:
            self._w = min(target, self._w + max(dt, 0.0) / self.resume_s)

        return GovernorState(w=self._w, target=target, binding=binding,
                             weights=weights, margins=(m_v, m_s, m_c))

    def reset(self, w: float = 1.0) -> None:
        """Force the weight (node restart, perception reset)."""
        self._w = float(np.clip(w, 0.0, 1.0))

    @property
    def w(self) -> float:
        """Last weight emitted, without advancing the ramp."""
        return self._w

    def describe(self) -> str:
        return (f'state governor: qdot_band={self.qdot_band:.3f} rad/s @ '
                f'{self.envelope_margin:.0%} envelope, sigma>{self.sigma_floor:.3f}'
                f'+{self.sigma_band:.3f}, d_sc>{self.sc_margin:.3f}'
                f'+{self.sc_band:.3f} m, resume={self.resume_s:.2f} s')


def governor_from_params(P, log=None):
    """Build a :class:`StateGovernor` from the parameter object, or ``None``.

    ``None`` when ``state_governor_enabled`` is false, so the caller's
    ``if self._gov is not None`` gate is the only branch and the off path is
    bit-identical to not having the module at all.
    """
    if not getattr(P, 'state_governor_enabled', False):
        return None
    gov = StateGovernor(
        qdot_band=P.governor_qdot_band,
        sigma_floor=P.singularity_sigma_floor,
        sigma_band=P.governor_sigma_band,
        sc_margin=P.self_collision_row_margin,
        sc_band=P.governor_sc_band,
        resume_s=P.governor_resume_s,
        envelope_margin=P.governor_envelope_margin,
    )
    if log is not None:
        log.info(gov.describe())
    return gov


def directional_fade(qddot_nom, qdot, rows, fade, k_brake):
    """Fade only what drives the binding margin DOWN.

    ``rows`` are the gradient rows ``a`` of the binding family (sigma_min or self-collision gap), with the
    convention of the rest of the filter: ``a . q_ddot`` > 0 raises the margin. For each row the component of
    the nominal along ``a`` is removed (times ``fade`` = 1 - w) when it is negative, and the velocity
    heading down the margin (``a . qdot`` < 0) is braked along ``a``. A nominal that helps the margin, or is
    orthogonal to it, passes through unchanged; ``fade = 0`` is the identity.
    """
    out = np.array(qddot_nom, dtype=np.float64, copy=True)
    for a in rows:
        n2 = float(a @ a)
        if n2 < 1e-12:
            continue
        c = float(a @ out)
        if c < 0.0:
            out -= fade * c * a / n2
        v = float(a @ qdot)
        if v < 0.0:
            out -= fade * k_brake * v * a / n2
    return out
