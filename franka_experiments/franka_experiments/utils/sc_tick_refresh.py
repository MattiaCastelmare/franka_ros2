"""Per-tick re-evaluation of the self-collision rows (Stage 5 extension, opt-in).

``sc_rows_refresh: snapshot`` (default) leaves the self-collision rows (a, h, ċ) as the
``cbf_update_rate_hz`` snapshot built them, at a joint state up to one rebuild period old;
only their k1 term sees the tick's q̇ (``build_row_rhs``). ``tick`` re-evaluates the SAME
capsule pairs (the snapshot's engaged set, in the same row order, so the QP's shape and
every other row are untouched) at the joint state chosen here, with this object's own
Pinocchio data: thread-safe against the concurrent 50 Hz rebuild, which owns the builder's
buffers and engagement state.

The state is the newest joint state, or (experiment only) the one received
``sc_state_delay_s`` earlier, or the newest one propagated by τ = its age + ``sc_predict_s``
under the last published command (q + q̇τ + ½q̈τ², q̇ + q̈τ). Experiment code for the
latency study (experiment/cbf-reactivity); see fr3_control.yaml.
"""
from __future__ import annotations

import bisect
import threading
from collections import deque

import numpy as np

from franka_experiments.utils.kinematics import CBFKinematics

#: The self-collision family's group id in ConstraintSnap.group (cbf_state_rows.G_SC).
_G_SC = 1


class JointStateHistory:
    """Receipt-stamped (q, q̇) history for the controlled-delay experiment.

    Appended from the joint-state callback, read from the QP thread, so guarded
    by a lock; bounded by ``maxlen`` (about 0.5 s at 1 kHz by default).
    """

    def __init__(self, maxlen: int = 600):
        self._buf = deque(maxlen=maxlen)
        self._lock = threading.Lock()

    def push(self, stamp: float, q: np.ndarray, qdot: np.ndarray) -> None:
        with self._lock:
            self._buf.append((float(stamp), q, qdot))

    def at_or_before(self, t: float):
        """The newest entry stamped <= *t*, or None when the history starts later."""
        with self._lock:
            buf = tuple(self._buf)
        if not buf or buf[0][0] > t:
            return None
        stamps = [b[0] for b in buf]
        return buf[bisect.bisect_right(stamps, t) - 1]


class ScTickRefresher:
    """Re-evaluate the snapshot's self-collision rows at a chosen joint state."""

    def __init__(self, builder, sc_model, sc_qi, sc_vi, nv: int = 7):
        import pinocchio as pin
        self._b = builder
        self._kin = CBFKinematics(sc_model)          # own data, shared read-only model
        self._q = pin.neutral(sc_model)
        self._v = np.zeros(sc_model.nv)
        self._qi = list(sc_qi)
        self._vi = list(sc_vi)
        self._nv = int(nv)
        self.n_refreshed = 0       # ticks whose sc rows were replaced
        self.n_skipped = 0         # ticks with sc rows that could not be matched
        self.last_wall_ms = float('nan')

    def refresh(self, con, q: np.ndarray, qdot: np.ndarray):
        """``con`` with its G_SC rows re-evaluated at (q, q̇), or ``con`` unchanged.

        Unchanged when the snapshot has no self-collision rows, carries no pair
        list (an older builder), or a pair lost its normal at the new state (then
        the row set would differ from the snapshot's; counted in ``n_skipped``).
        """
        import time
        pairs = getattr(con, 'sc_pairs', None)
        if not pairs:
            return con
        idx = np.flatnonzero(con.group == _G_SC)
        if idx.size != len(pairs):
            self.n_skipped += 1
            return con
        t0 = time.perf_counter()
        for k, (iq, iv) in enumerate(zip(self._qi, self._vi)):
            self._q[iq] = q[k]
            self._v[iv] = qdot[k]
        self._kin.update(self._q, self._v, with_jdot=True)
        rows, got, gaps = self._b.evaluate_pairs(self._kin, self._v, pairs)
        if list(got) != list(pairs):
            self.n_skipped += 1
            self.last_wall_ms = (time.perf_counter() - t0) * 1e3
            return con
        A = con.A.copy()
        h = con.h_bar.copy()
        c = con.jdot_qdot.copy()
        G = con.G.copy()
        for r, (a, hh, jdq, _lbl) in zip(idx, rows):
            A[r] = a
            h[r] = hh
            c[r] = jdq
            G[r, :self._nv] = -a
        self.n_refreshed += 1
        self.last_wall_ms = (time.perf_counter() - t0) * 1e3
        # The snapshot's closest pair is always among its engaged pairs (they are
        # the closest max_rows), so the minimum over the re-evaluated pairs is the
        # fresh closest gap (a non-engaged pair overtaking it within one rebuild
        # period would be missed until the next rebuild, as in snapshot mode).
        return con._replace(A=A, h_bar=h, jdot_qdot=c, G=G, d_sc_min=float(min(gaps)))


def predict_state(q: np.ndarray, qdot: np.ndarray, qddot: np.ndarray, tau: float):
    """(q, q̇) after *tau* seconds of the constant acceleration *qddot*."""
    return q + qdot * tau + 0.5 * qddot * tau * tau, qdot + qddot * tau
