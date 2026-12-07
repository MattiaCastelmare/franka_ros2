"""The CBF's rows, handed to the MPC: a shield-aware MPC (2/12/2026).

WHY
---
Behind the MPC the CBF corrected the command on 25-49 % of the ticks of the real MPC + CBF runs
(F3n, F3_B4m, B4m), and the two fought: the MPC re-planned from the state the shield had bent, without
knowing why, and the shield bent the new plan again. The counterfactual of scripts/mpc_cbf_alignment.py
(the real filter open loop on the MPC-alone bag F2n_mpc) put the correction on the obstacle rows with the
person near (92 % of its energy), not on the limits or the slew; in 69 % of the corrections the MPC was
already paying slack on its own, stricter rows. The two controllers had different answers for the same
emergency.

So the CBF publishes the rows of its QP and the MPC puts them on its first input u_0: the command the MPC
sends is then one the shield lets through, whenever one exists, and the shield is left with what only it
can see (latency, the 4 ms between the two, model error).

THE ROWS
--------
The CBF's QP is  min ‖q̈ − q̈_nom‖² + Σ ρ_g s_g²  s.t.  a_iᵀq̈ + s_g(i) ≥ −h_i  (G = [−A | −1], G x ≤ h_qp),
with h_i = build_row_rhs: for a barrier row (obstacle, self-collision, joint limit, singularity, workspace)
    h_i = k1·(a_iᵀq̇_cbf − v_obs,i) + k0·h̄_i + ċ_i (+ b_ff,i),
for a rate-cap row (retreat / task-space speed, stored with a negated a)
    h_i = (v_cap,i + a_iᵀq̇)/T.
Both are affine in the joint velocity, h_i(q̇) = h_base,i + γ_i·a_iᵀq̇ (γ = k1 or 1/T), and h_base, γ and a are
constant between two rebuilds of the CBF's geometry (50 Hz). That is what is published, once per rebuild, so the
MPC evaluates the bound at ITS state q̇_0 (the predicted one, input_delay_s ahead):
    a_iᵀu_0 + s ≥ −h_base,i − γ_i·a_iᵀq̇_0.
The soft prediction rows (G_PRED) are a price, not a barrier: left out.

THE SLEW BOX
------------
The CBF's own q̈ moves by at most max_qddot_delta per QP tick (a HARD box, its rows are soft). The MPC's slew
is soft and cheap next to these rows: in the closed-loop replay of F2n_mpc it followed each new row set (50 Hz,
depth noise in h̄) at once, 2 rad/s² in one 4 ms tick, and the shield cut it back to its own pace on half of the
ticks it still acted. So the rate is published too, and the MPC keeps u_0 inside the same box around the CBF's
last output (MPCProblem.u0_box): the same priorities as the CBF, box first, rows on their slack.

MESSAGE (std_msgs/Float64MultiArray on /cbf/shield_rows)
    [VERSION, snap_id, stamp, n, slew_rate, ρ_0..ρ_7, then n × (a_1..a_NV, h_base, γ, group, source)]
    slew_rate [rad/s³] max_qddot_delta · qp_rate_hz of the CBF's slew box, 0 = no box
    snap_id   counts the CBF's rebuilds (a new value = a new row set)
    stamp     [s] node clock of the rebuild's distance data
    ρ_g       the CBF's slack price of each family (cbf_state_rows.GROUP_NAMES order)
    source    0 = real_time_distance (depth), 1.. = extra distance topics (1: human_distance), −1 = not an obstacle
n = 0 is a heartbeat: the CBF runs and has no rows (the MPC then adds none).

Pure numpy, no ROS.
"""
from __future__ import annotations

from typing import NamedTuple, Optional, Sequence

import numpy as np

from franka_experiments.utils.constants import NUM_JOINTS

VERSION = 2.0
DEFAULT_TOPIC = '/cbf/shield_rows'
NV = NUM_JOINTS          # 7 on the FR3 (6 on the iisy)
N_GROUPS = 8
HEAD = 5 + N_GROUPS
ROW = NV + 4


class ShieldRows(NamedTuple):
    snap_id: float
    stamp: float
    A: np.ndarray        # (n, NV)
    h_base: np.ndarray   # (n,)
    gain: np.ndarray     # (n,) γ: ∂h/∂(aᵀq̇)
    group: np.ndarray    # (n,) int, cbf_state_rows.G_*
    source: np.ndarray   # (n,) int
    rho: np.ndarray      # (8,) the CBF's slack price per family
    slew_rate: float = 0.0   # [rad/s³] the CBF's slew box, 0 = none

    @property
    def n(self) -> int:
        return int(self.A.shape[0])

    def lower(self, qd0) -> np.ndarray:
        """The bound on aᵀu_0 at the joint velocity qd0: −h_base − γ·aᵀq̇_0."""
        return -self.h_base - self.gain * (self.A @ np.asarray(qd0, dtype=np.float64))


def rows_from_snapshot(con, h_qp, qdot, qdot_cbf, *, k1: float, retreat_horizon: float,
                       speed_horizon: float, exclude_groups: Sequence[int] = ()) -> tuple:
    """(A, h_base, γ, group, source) of the CBF's rows this tick, from its snapshot and the h_qp it built
    (cbf_qp_assembly.build_row_rhs): each row's q̇ part taken out, so that h(q̇) = h_base + γ·aᵀq̇."""
    n_c = con.A.shape[0]
    h = np.asarray(h_qp[:n_c], dtype=np.float64)
    gain = np.empty(n_c)
    k1_row = getattr(con, 'k1_row', None)
    gain[:] = k1 if k1_row is None else k1_row
    q_ref = np.tile(np.asarray(qdot_cbf, dtype=np.float64), (n_c, 1))
    if con.n_cap:
        t0, r = n_c - con.n_cap, con.n_rtr
        gain[t0:t0 + r] = 1.0 / float(retreat_horizon)
        gain[t0 + r:] = 1.0 / float(speed_horizon)
        q_ref[t0:] = np.asarray(qdot, dtype=np.float64)
    h_base = h - gain * np.einsum('ij,ij->i', con.A, q_ref)
    group = np.asarray(con.group, dtype=np.int64)
    source = np.full(n_c, -1, dtype=np.int64)
    for i, lbl in enumerate(con.links):
        core = str(lbl)
        for p in ('pred:', 'cap:', 'spd:'):
            if core.startswith(p):
                core = core[len(p):]
        if group[i] in (0, 4, 5, 6):          # obstacle-type rows: G_OBS, G_CAP, G_SPD, G_PRED
            source[i] = int(core.split(':', 1)[0]) if ':' in core and core.split(':', 1)[0].isdigit() else 0
    keep = ~np.isin(group, list(exclude_groups))
    return con.A[keep], h_base[keep], gain[keep], group[keep], source[keep]


def encode(snap_id: float, stamp: float, A, h_base, gain, group, source, rho, slew_rate: float = 0.0) -> list:
    """The message data (a list of floats)."""
    A = np.asarray(A, dtype=np.float64).reshape(-1, NV)
    n = A.shape[0]
    rho = np.asarray(rho, dtype=np.float64)
    if rho.shape != (N_GROUPS,):
        raise ValueError(f'rho must have {N_GROUPS} entries')
    body = np.column_stack((A, np.asarray(h_base, float), np.asarray(gain, float),
                            np.asarray(group, float), np.asarray(source, float))) if n else np.zeros((0, ROW))
    return ([VERSION, float(snap_id), float(stamp), float(n), float(slew_rate)] + rho.tolist()
            + body.ravel().tolist())


def decode(data) -> Optional[ShieldRows]:
    """ShieldRows of a message, or None if it is not one (wrong version or size)."""
    d = np.asarray(data, dtype=np.float64)
    if d.size < HEAD or d[0] != VERSION:
        return None
    n = int(d[3])
    if n < 0 or d.size != HEAD + n * ROW:
        return None
    body = d[HEAD:].reshape(n, ROW)
    return ShieldRows(snap_id=float(d[1]), stamp=float(d[2]), A=body[:, :NV].copy(), h_base=body[:, NV].copy(),
                      gain=body[:, NV + 1].copy(), group=body[:, NV + 2].astype(np.int64),
                      source=body[:, NV + 3].astype(np.int64), rho=d[5:HEAD].copy(), slew_rate=float(d[4]))


def tightest(rows: ShieldRows, n: int, qd0, u_ref) -> tuple:
    """(A, h_base, γ, group) of the n rows closest to binding at u_ref: margin (aᵀu_ref − lower)/‖a‖ ascending.
    All of them, in that order, when there are no more than n."""
    lower = rows.lower(qd0)
    norm = np.maximum(np.linalg.norm(rows.A, axis=1), 1e-12)
    margin = (rows.A @ np.asarray(u_ref, dtype=np.float64) - lower) / norm
    keep = np.argsort(margin, kind='stable')[:max(int(n), 0)]
    return rows.A[keep], rows.h_base[keep], rows.gain[keep], rows.group[keep]
