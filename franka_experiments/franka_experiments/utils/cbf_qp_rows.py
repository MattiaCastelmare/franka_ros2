"""Stage 5 P2/P3 (experiment/cbf-reactivity, opt-in): per-row slack, row normalisation,
lexicographic barrier priority, and slew as a SOFT, lower-priority constraint.

The shipped QP (``cbf_qp_assembly`` + ``CBFSafetyFilter._solve``) is

    min ½‖q̈ − t‖² + Σ_g ½ρ_g s_g²   s.t.  a_iᵀq̈ + m_i s_{g(i)} ≥ b_i,  box_lb ≤ q̈ ≤ box_ub,  s ≥ 0

with ONE slack per family and the hard box = state box ∩ slew box. Stage 4 of the root-cause study
derived its two defects (``sg_rootcause_20261125/tables/constraint_math.md``):

* RC-2: for one active row the emitted violation is r / (1 + ρ‖a‖²) > 0 whenever the target pushes
  into the row, feasible or not; the price is ρ‖a‖², so it depends on the row's gradient norm (pose,
  family), not on ρ alone;
* RC-3: the slew (jerk) box is HARD while every barrier is SOFT, so where they conflict the comfort
  limit wins over safety.

This module builds the alternative, from the node's own ``G, h`` (family layout) so that every row
builder upstream is untouched:

* **normalisation** (``normalize``): row i is divided by ``n_i = max(‖a_i‖, floor)``. A positive
  scaling of an inequality does not change its feasible set, so the HARD constraint set is
  identical; what changes is the slack's unit: ŝ_i = s_i / n_i is the Euclidean distance in q̈-space
  [rad/s²] from the half-space, so one price means the same thing for every family and pose. Rows
  with ‖a_i‖ < floor (no control authority) are counted (``n_tiny``) and scaled by 1/floor, never by
  1/‖a_i‖, which would turn a degenerate row into an arbitrarily large demand.
* **per-row slack** (every row, every family): no row can be relaxed by another row's slack.
* ``mode``:
    - ``row_quadratic``: ½ ρ_g ŝ_i² / m_i² per row (ρ_g = the family's price);
    - ``row_l1``: barrier rows priced LINEARLY, l1·ŝ_i / m_i (+ a 1e-6 quadratic for OSQP). Exact
      only when l1 exceeds the row's optimal dual multiplier λ_i*, which is NOT bounded a priori
      (it grows as rows become nearly parallel or conflict with the box); the module never assumes
      exactness, and the offline comparison measures λ*;
    - ``lexicographic``: (A) minimise Σ_i ŝ_i / m_i over the barrier rows, subject to the rows, the
      HARD PHYSICAL box (the state box; never the slew box) and the physical torque-rate rows;
      (B) solve the row_quadratic problem with every barrier slack also bounded, ŝ_i ≤ ŝ_i* + δ. Zero barrier slack is therefore selected
      whenever the barrier rows are simultaneously satisfiable inside the physical bounds (up to
      the solver tolerance), whatever the target and whatever the prices.
* rate-cap rows (families ``cap``, ``spd``) are not barriers: they keep a quadratic price ρ_g in
  every mode and are free in stage (A).
* **slew** (``slew_soft``): the box ``q̈_prev ± Δ`` becomes two soft rows per joint with one slack
  σ_j ≥ 0. The hard box is then the state box only. With ``lexicographic`` the order is STRICT and
  takes one more stage: (A) barrier slack, (S) min Σσ_j given ŝ ≤ ŝ* + δ, (B) tracking given
  ŝ ≤ ŝ* + δ and σ ≤ σ* + δ — safety > smoothing > tracking, and the slew yields only as much as
  safety needs. (A single large slew price instead made stage B too ill-conditioned for OSQP:
  max_iter reached at ρ_slew = 1e4 with the barrier slack bounded.) With ``row_quadratic`` /
  ``row_l1`` σ is priced ½ρ_slew σ² and the order between a barrier (ρ_g) and the slew is only that
  of their prices.
* **torque rate** (``tau_lim > 0``): HARD rows ``|M(q)(q̈ − q̈_prev)| ≤ tau_lim`` per joint, the
  physical limit (libfranka kMaxTorqueRate 1000 N·m/s times the command period). Their feasibility
  with the state box is NOT guaranteed in general (a large velocity-box correction can need a
  larger torque step); if stage A or B is then infeasible the node's brake fallback answers, and
  this is counted.

Pure numpy + scipy + osqp: no ROS import.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Optional

import numpy as np
from scipy import sparse

#: Family indices, as cbf_state_rows.GROUP_NAMES: obs, sc, qlim, sing, cap, spd, ssb.
N_FAM = 7
BARRIER_FAMILIES = (0, 1, 2, 3, 6)
INF = np.inf
EPS_P = 1e-6        # quadratic regularisation of unpriced / linearly priced columns
#: Stage A's q̈ regularisation. Stage A is an exact-penalty L1 problem in disguise: Σŝ (price 1 per
#: unit of normalised slack) against ε/2‖q̈ − t‖². Its slack is zero whenever the rows are feasible
#: iff 1 exceeds the multipliers of min ε/2‖q̈ − t‖² s.t. the rows, which scale with ε (≤ ε‖q̈ − t‖
#: for one unit-norm row; ‖q̈ − t‖ is bounded by the box). 1e-4 keeps that margin by orders of
#: magnitude and conditions OSQP far better than 1e-6 (measured: 1e-6 returned 'solved inaccurate'
#: on a soft-slew, infeasible-row test).
EPS_A = 1e-4
#: Curvature of the slack columns in the L1 stages A (barrier slack) and S (slew violation). Σŝ +
#: ½ε_L Σŝ² still has ŝ = 0 as its exact minimiser whenever zero slack is feasible (the gradient at
#: 0 is 1 > 0 for any ε_L: exact penalty with price 1); ε_L only matters when slack is unavoidable,
#: where it spreads the slack instead of returning an LP vertex. With ε_L = EPS_P (1e-6) the stages
#: are near-LPs and OSQP hit max_iter on 1–3 ticks per T3/T4e replay (C-085).
EPS_L = 1e-2
#: Relative part of the lexicographic tolerance: stage B bounds ŝ_i ≤ ŝ*_i + δ + LEX_REL·ŝ*_i (and
#: σ likewise). Zero-slack ticks keep the absolute δ (the guarantee is unchanged); where slack is
#: unavoidable (e.g. a ball inside the robot, ŝ* ≈ 16–31) a δ of 1e-5 alone left a sliver-thin
#: feasible region on which OSQP reached max_iter (C-085).
LEX_REL = 1e-2


def decompose_rows(G: np.ndarray, h: np.ndarray, nv: int, n_fam: int = N_FAM):
    """The node's family-layout rows ``G x ≤ h`` → (A, b, m, grp) with ``a_iᵀq̈ + m_i s ≥ b_i``.

    G = [−A | −m_i e_{g(i)} | (row_l1 slots)]. Exactly one family column is non-zero per row in the
    layouts this module accepts (the node refuses row_l1 obstacle slots together with it).
    """
    A = -np.asarray(G[:, :nv], dtype=np.float64)
    b = -np.asarray(h, dtype=np.float64)
    S = -np.asarray(G[:, nv:nv + n_fam], dtype=np.float64)
    grp = np.argmax(np.abs(S), axis=1)
    m = S[np.arange(len(grp)), grp]
    return A, b, m, grp


@dataclass
class RowQPResult:
    x: Optional[np.ndarray]           # (nv,) q̈, or None when no stage solved
    s_row: np.ndarray                 # (n_c,) slack per row in the row's ORIGINAL units (b − aᵀq̈ relief)
    sigma: np.ndarray                 # (nv,) slew slack (0 when the slew is hard)
    status: str
    n_solves: int
    ms: float
    n_tiny: int
    lex_sum: float = float('nan')     # Σ ŝ* of stage A (lexicographic only)
    per_stage_ms: list = field(default_factory=list)


class _Structured:
    """One OSQP instance over a FIXED sparsity pattern (capacity R rows of barriers).

    Decision x = [q̈ (nv); ŝ (R); σ (nv if slew soft)].
    Constraint rows: R CBF rows [â_i | e_i | 0], 2·nv slew rows (soft), nv torque-rate rows, then
    the identity over x. Every structural entry is stored explicitly (zeros included), so
    ``update(Ax=...)`` stays valid whatever the row values are; unused CBF rows have â = 0,
    l = −inf, u = +inf, and their slack is bounded to [0, 0].
    """

    def __init__(self, nv, R, soft_slew, tau_rows, P_diag, q, eps_abs, eps_rel, max_iter, polish):
        self.nv, self.R, self.soft, self.tau = nv, R, bool(soft_slew), bool(tau_rows)
        nsig = nv if self.soft else 0
        self.nx = nv + R + nsig
        r, c = [], []
        row = 0
        for i in range(R):                              # CBF rows
            r += [row] * (nv + 1); c += list(range(nv)) + [nv + i]; row += 1
        self.r_slew = row
        if self.soft:
            for j in range(nv):                         # q̈_j − σ_j ≤ prev + Δ
                r += [row, row]; c += [j, nv + R + j]; row += 1
            for j in range(nv):                         # q̈_j + σ_j ≥ prev − Δ
                r += [row, row]; c += [j, nv + R + j]; row += 1
        self.r_tau = row
        if self.tau:
            for j in range(nv):
                r += [row] * nv; c += list(range(nv)); row += 1
        self.r_box = row
        for k in range(self.nx):
            r.append(row + k); c.append(k)
        self.m = row + self.nx
        self._r, self._c = np.array(r), np.array(c)
        ids = np.arange(1, len(r) + 1, dtype=np.float64)
        Aid = sparse.csc_matrix((ids, (self._r, self._c)), shape=(self.m, self.nx))
        self._perm = (Aid.data - 1).astype(np.intp)     # csc position -> triplet index
        self._A = Aid.copy()
        self._P = sparse.diags(np.asarray(P_diag, dtype=np.float64), format='csc')
        self._q = np.asarray(q, dtype=np.float64)
        self._kw = dict(eps_abs=eps_abs, eps_rel=eps_rel, max_iter=max_iter, polish=polish,
                        warm_start=True, verbose=False)
        self._prob = None
        #: compute_opts o8: pass Ax / Px to OSQP only when their values changed since the last call
        #: (the rows change at the rebuild rate, stage A's P never). Off = the historical calls.
        self.skip_unchanged = False
        self._last_Ax = None
        self._last_Px = None
        self.n_skip_Ax = 0
        self.n_skip_Px = 0

    def values(self, An, M):
        """Constraint-matrix values in CSC order, for the triplet order built in __init__."""
        nv, R = self.nv, self.R
        parts = [np.hstack([An, np.ones((R, 1))]).ravel()]
        if self.soft:
            parts += [np.tile([1.0, -1.0], nv), np.tile([1.0, 1.0], nv)]
        if self.tau:
            parts.append(np.asarray(M, dtype=np.float64).ravel())
        parts.append(np.ones(self.nx))
        return np.concatenate(parts)[self._perm]

    def solve(self, Ax, l, u, P_diag=None, q=None, x0=None):
        import osqp
        if q is not None:
            self._q = np.asarray(q, dtype=np.float64)
        if P_diag is not None:
            self._P = sparse.diags(np.asarray(P_diag, dtype=np.float64), format='csc')
        if self._prob is None:
            self._A.data = Ax
            self._prob = osqp.OSQP()
            self._prob.setup(P=self._P, q=self._q, A=self._A, l=l, u=u, **self._kw)
            if self.skip_unchanged:
                self._last_Ax = np.array(Ax, dtype=np.float64, copy=True)
                self._last_Px = np.array(self._P.data, dtype=np.float64, copy=True)
        elif self.skip_unchanged:
            kw = dict(q=self._q, l=l, u=u)
            if np.array_equal(Ax, self._last_Ax):
                self.n_skip_Ax += 1
            else:
                kw['Ax'] = Ax
                self._last_Ax = np.array(Ax, dtype=np.float64, copy=True)
            if P_diag is not None:
                if np.array_equal(self._P.data, self._last_Px):
                    self.n_skip_Px += 1
                else:
                    kw['Px'] = self._P.data
                    self._last_Px = np.array(self._P.data, dtype=np.float64, copy=True)
            self._prob.update(**kw)
        else:
            kw = dict(q=self._q, l=l, u=u, Ax=Ax)
            if P_diag is not None:
                kw['Px'] = self._P.data
            self._prob.update(**kw)
        if x0 is not None:
            self._prob.warm_start(x=x0)
        return self._prob.solve()


class RowSlackQP:
    """Stage 5 P2/P3 QP. One instance per node; see the module docstring."""

    def __init__(self, nv: int, rho_family, *, mode: str, normalize: bool, floor: float,
                 l1: float, delta: float, slew_soft: bool, rho_slew: float, tau_rows: bool,
                 max_iter: int = 4000, eps_abs: float = 1e-5, eps_rel: float = 1e-5,
                 capacity: int = 64, accept_inaccurate: bool = False,
                 certificate_skip: bool = False, capacity_policy: str = 'grow',
                 skip_unchanged: bool = False):
        if mode not in ('row_quadratic', 'row_l1', 'lexicographic'):
            raise ValueError(f'cbf_slack_mode={mode!r}: expected row_quadratic, row_l1 or lexicographic')
        self.nv = nv
        self.rho = np.asarray(rho_family, dtype=np.float64)
        self.mode, self.normalize, self.floor = mode, bool(normalize), float(floor)
        self.l1, self.delta = float(l1), float(delta)
        self.soft, self.rho_slew, self.tau = bool(slew_soft), float(rho_slew), bool(tau_rows)
        self.max_iter, self.eps_abs, self.eps_rel = int(max_iter), float(eps_abs), float(eps_rel)
        self.R = int(capacity)
        self._ok = (1, 2) if accept_inaccurate else (1,)
        self._inst = {}
        self.n_grow = 0
        # compute_opts (2026-12-01, utils/compute_opts.py); every default = the historical behaviour.
        if capacity_policy not in ('grow', 'bucket'):
            raise ValueError(f'capacity_policy={capacity_policy!r}: expected grow or bucket')
        self.certificate_skip = bool(certificate_skip)      # o2
        self.capacity_policy = capacity_policy             # o3
        self.skip_unchanged = bool(skip_unchanged)         # o8
        self.n_cert_skip = 0
        self.n_cap_change = 0
        self._shrink_run = 0

    # ── structure cache ─────────────────────────────────────────────────
    def _get(self, stage):
        key = (stage, self.R)
        if key not in self._inst:
            nx = self.nv + self.R + (self.nv if self.soft else 0)
            self._inst[key] = _Structured(self.nv, self.R, self.soft, self.tau, np.ones(nx),
                                          np.zeros(nx), self.eps_abs, self.eps_rel, self.max_iter,
                                          polish=True)
            self._inst[key].skip_unchanged = self.skip_unchanged
        return self._inst[key]

    #: o3 capacity buckets (rows). Beyond the last one the capacity doubles, as in 'grow'.
    BUCKETS = (8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128)
    #: o3: consecutive solves that fit a smaller bucket before the capacity shrinks (0.5 s at 100 Hz).
    SHRINK_DWELL = 50

    @classmethod
    def _bucket(cls, n_c: int) -> int:
        for b in cls.BUCKETS:
            if n_c <= b:
                return b
        b = cls.BUCKETS[-1]
        while b < n_c:
            b *= 2
        return b

    def _size_capacity(self, n_c: int) -> None:
        """o3: grow at once to the smallest bucket that holds n_c (never truncate a safety row);
        shrink to it only after SHRINK_DWELL consecutive solves that fit. One cached OSQP instance
        per (stage, capacity): a capacity met again is reused, warm, without a new setup."""
        want = self._bucket(n_c)
        if not self._inst:                       # nothing set up yet (start, or after reset())
            self.R = want
            self._shrink_run = 0
            return
        if want > self.R:
            self.R = want
            self.n_cap_change += 1
            self._shrink_run = 0
        elif want < self.R:
            self._shrink_run += 1
            if self._shrink_run >= self.SHRINK_DWELL:
                self.R = want
                self.n_cap_change += 1
                self._shrink_run = 0
        else:
            self._shrink_run = 0

    @staticmethod
    def _zero_slack_certificate(An, bn, bar, target, lb, ub, prev):
        """o2: a q̈ with lb ≤ q̈ ≤ ub and Âᵢq̈ ≥ b̂ᵢ for every live barrier row i (no tolerance),
        or None. Candidates: clip(target, lb, ub), then the previous command if it is in the box."""
        Ab, bb = An[bar], bn[bar]
        t = np.clip(np.asarray(target, dtype=np.float64), lb, ub)
        if np.all(Ab @ t >= bb):
            return t
        if prev is not None:
            p = np.asarray(prev, dtype=np.float64)
            if np.all(p >= lb) and np.all(p <= ub) and np.all(Ab @ p >= bb):
                return p.copy()
        return None


    def reset(self):
        """Forget every OSQP instance (after a failure: never warm-start from a bad iterate)."""
        self._inst.clear()

    # ── one tick ─────────────────────────────────────────────────────────
    def solve(self, A, b, m, grp, target, lb, ub, *, prev=None, slew_delta=0.0, M=None,
              tau_lim=0.0) -> RowQPResult:
        nv = self.nv
        n_c = 0 if A is None else int(A.shape[0])
        if self.capacity_policy == 'bucket':
            self._size_capacity(n_c)
        while n_c > self.R:                     # grow, never truncate a safety row
            self.R *= 2
            self.n_grow += 1
            if self.capacity_policy == 'grow':
                self._inst.clear()
        R = self.R
        nrm = np.linalg.norm(A, axis=1) if n_c else np.zeros(0)
        n_tiny = int(np.sum(nrm < self.floor)) if n_c else 0
        sc = (1.0 / np.maximum(nrm, self.floor)) if (self.normalize and n_c) else np.ones(n_c)
        An = np.zeros((R, nv)); bn = np.full(R, -INF)
        if n_c:
            An[:n_c] = A * sc[:, None]
            bn[:n_c] = b * sc
        mm = np.ones(R); mm[:n_c] = np.where(m > 0, m, 1.0) if n_c else 1.0
        is_bar = np.zeros(R, dtype=bool)
        g = np.full(R, -1)
        if n_c:
            g[:n_c] = grp
            is_bar[:n_c] = np.isin(grp, BARRIER_FAMILIES)
        live = np.zeros(R, dtype=bool); live[:n_c] = True
        tau_on = self.tau and M is not None and tau_lim > 0.0
        Mx = M if tau_on else np.zeros((nv, nv))
        prev = np.zeros(nv) if prev is None else np.asarray(prev, dtype=np.float64)

        # constraint bounds (shared by every stage)
        l_rows = [bn]; u_rows = [np.full(R, INF)]
        if self.soft:
            l_rows += [np.full(nv, -INF), prev - slew_delta]
            u_rows += [prev + slew_delta, np.full(nv, INF)]
        if self.tau:
            lim = tau_lim if tau_on else INF
            Mp = Mx @ prev
            l_rows.append(Mp - lim); u_rows.append(Mp + lim)
        nx = nv + R + (nv if self.soft else 0)
        s_ub = np.where(live, INF, 0.0)
        x_lb = np.r_[lb, np.zeros(R), np.zeros(nv) if self.soft else []]
        x_ub = np.r_[ub, s_ub, np.full(nv, INF) if self.soft else []]

        # stage costs
        rho_row = np.where(g >= 0, self.rho[np.clip(g, 0, N_FAM - 1)], 1.0) / mm ** 2
        P_main = np.r_[np.ones(nv), np.where(live, rho_row, 1.0),
                       np.full(nv, self.rho_slew) if self.soft else []]
        q_main = np.r_[-np.asarray(target, dtype=np.float64), np.zeros(R),
                       np.zeros(nv) if self.soft else []]
        t0 = time.perf_counter(); stage_ms = []; n_solves = 0; lex_sum = float('nan')
        if self.mode == 'row_l1':
            P_main[nv:nv + R] = np.where(live & is_bar, EPS_P, P_main[nv:nv + R])
            q_main[nv:nv + R] = np.where(live & is_bar, self.l1 / mm, 0.0)

        x0 = None
        if self.mode == 'lexicographic':
            cert = None
            if self.certificate_skip and n_c and np.any(is_bar) and not tau_on:
                cert = self._zero_slack_certificate(An, bn, live & is_bar, target, lb, ub, prev)
            if cert is not None:
                # o2: a q̈ in the stage-A box satisfies every normalised barrier row with zero slack,
                # so stage A's optimum Σŝ/m is 0 (the lexicographic formulation of the module
                # docstring): skip the solve, bound stage B exactly as for ŝ* = 0.
                self.n_cert_skip += 1
                lex_sum = 0.0
                x_ub = x_ub.copy()
                x_ub[nv:nv + R] = np.where(live & is_bar, self.delta, x_ub[nv:nv + R])
                x0 = np.zeros(nx)
                x0[:nv] = cert
                if n_c:
                    x0[nv:nv + n_c] = np.maximum(bn[:n_c] - An[:n_c] @ cert, 0.0)
                    x0[nv:nv + R][live & is_bar] = 0.0
                if self.soft:
                    x0[nv + R:] = np.maximum(np.abs(cert - prev) - slew_delta, 0.0)
            elif n_c and np.any(is_bar):
                # (A) min Σ ŝ_i/m_i over barrier rows. Non-barrier slacks free (EPS_P), the slew
                # switched off (σ pinned to 0, its rows unbounded) and the q̈ term only
                # regularising (EPS_A): "how little barrier slack is possible inside the PHYSICAL
                # bounds", nothing else.
                PA = np.r_[np.full(nv, EPS_A), np.full(R, EPS_L),
                           np.full(nv, EPS_L) if self.soft else []]
                qA = np.r_[-EPS_A * np.asarray(target, dtype=np.float64),
                           np.where(live & is_bar, 1.0 / mm, 0.0), np.zeros(nv) if self.soft else []]
                stA = self._get('A')
                l = np.r_[np.concatenate(l_rows), x_lb]; u = np.r_[np.concatenate(u_rows), x_ub]
                if self.soft:
                    l[stA.r_slew:stA.r_tau] = -np.inf; u[stA.r_slew:stA.r_tau] = np.inf
                    l[stA.r_box + nv + R:] = 0.0; u[stA.r_box + nv + R:] = 0.0
                ta = time.perf_counter()
                rA = stA.solve(stA.values(An, Mx), l, u, P_diag=PA, q=qA); n_solves += 1
                stage_ms.append((time.perf_counter() - ta) * 1e3)
                if rA.info.status_val not in self._ok:
                    self.reset()
                    return RowQPResult(None, np.zeros(n_c), np.zeros(nv), f'A:{rA.info.status}',
                                       n_solves, (time.perf_counter() - t0) * 1e3, n_tiny,
                                       per_stage_ms=stage_ms)
                s_star = np.maximum(rA.x[nv:nv + R], 0.0)
                lex_sum = float(np.sum(s_star[live & is_bar]))
                x_ub = x_ub.copy()
                x_ub[nv:nv + R] = np.where(live & is_bar, s_star + self.delta + LEX_REL * s_star, x_ub[nv:nv + R])
                x0 = rA.x.copy()
                if self.soft:
                    x0[nv + R:] = np.maximum(np.abs(x0[:nv] - prev) - slew_delta, 0.0)
            if self.soft and np.isfinite(slew_delta):
                # (S) min Σσ_j: the least slew violation compatible with the barrier slack just
                # fixed. Smoothing yields to safety, and only as much as safety needs.
                PS = np.r_[np.full(nv, EPS_A), np.full(R, EPS_L), np.full(nv, EPS_L)]
                qS = np.r_[-EPS_A * np.asarray(target, dtype=np.float64), np.zeros(R), np.ones(nv)]
                stS = self._get('S')
                l = np.r_[np.concatenate(l_rows), x_lb]; u = np.r_[np.concatenate(u_rows), x_ub]
                ts = time.perf_counter()
                rS = stS.solve(stS.values(An, Mx), l, u, P_diag=PS, q=qS, x0=x0); n_solves += 1
                stage_ms.append((time.perf_counter() - ts) * 1e3)
                if rS.info.status_val not in self._ok:
                    self.reset()
                    return RowQPResult(None, np.zeros(n_c), np.zeros(nv), f'S:{rS.info.status}',
                                       n_solves, (time.perf_counter() - t0) * 1e3, n_tiny, lex_sum,
                                       stage_ms)
                sig_star = np.maximum(rS.x[nv + R:], 0.0)
                x_ub = x_ub.copy()
                x_ub[nv + R:] = sig_star + self.delta + LEX_REL * sig_star
                P_main[nv + R:] = EPS_P               # bounded, no longer priced
                x0 = rS.x

        stB = self._get('B')
        Ax = stB.values(An, Mx)
        l = np.r_[np.concatenate(l_rows), x_lb]; u = np.r_[np.concatenate(u_rows), x_ub]
        tb = time.perf_counter()
        r = stB.solve(Ax, l, u, P_diag=P_main, q=q_main, x0=x0)
        n_solves += 1
        stage_ms.append((time.perf_counter() - tb) * 1e3)
        ms = (time.perf_counter() - t0) * 1e3
        status = str(r.info.status)
        if r.info.status_val not in self._ok:
            self.reset()
            if x0 is None:
                return RowQPResult(None, np.zeros(n_c), np.zeros(nv), status, n_solves, ms,
                                   n_tiny, lex_sum, stage_ms)
            # Stage B (tracking) failed after A (and S) solved: the last solved stage's iterate
            # is inside the hard box with the least barrier slack (and the least slew violation)
            # and only tracks the target weakly (EPS_A). That is a safety answer; a brake would
            # ignore every barrier row. Reported as B_fallback, never as a solved tick.
            r = SimpleNamespace(x=x0)
            status = f'B_fallback:{status}'
        x = np.clip(r.x[:nv], lb, ub)
        s_hat = np.maximum(r.x[nv:nv + n_c], 0.0)
        s_orig = s_hat / sc if n_c else s_hat
        sigma = np.maximum(r.x[nv + R:], 0.0) if self.soft else np.zeros(nv)
        return RowQPResult(x, s_orig, sigma, status, n_solves, ms, n_tiny, lex_sum, stage_ms)
