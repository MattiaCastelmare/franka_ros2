"""Rate-limited logging, formatting and lightweight profiling: ``ThrottledLogger``, ``vec_to_str``, ``PerfTimer``,
``quiet_stderr`` and the one-line CBF / MPC diagnostic formatters. Nothing domain-specific is computed here."""

from __future__ import annotations

import contextlib
import os
import sys
from typing import Optional

import numpy as np

from franka_experiments.utils.cbf_zones import ZONE_NAMES


class ThrottledLogger:
    """Rate-limited logging wrapper.

    Usage::

        self._tlog = ThrottledLogger(self.get_logger(), period_s=1.0)

        # inside callback:
        if self._tlog.due(t):
            self._tlog.info(f'[t={t:.1f}s] some message')
    """

    def __init__(self, logger, *, period_s: float = 1.0) -> None:
        self._logger = logger
        self._period = period_s
        self._last_t: float = -period_s  # ensures first call fires

    def due(self, t: float) -> bool:
        """Return ``True`` (and update timestamp) if at least *period_s* elapsed."""
        if t - self._last_t >= self._period:
            self._last_t = t
            return True
        return False

    def info(self, msg: str) -> None:
        """Log at INFO level (unconditionally — gate with :meth:`due`)."""
        self._logger.info(msg)

    def debug(self, msg: str) -> None:
        """Log at DEBUG level (unconditionally — gate with :meth:`due`)."""
        self._logger.debug(msg)

    def warn(self, msg: str) -> None:
        """Log at WARN level (unconditionally — gate with :meth:`due`)."""
        self._logger.warn(msg)

    @property
    def last_t(self) -> float:
        return self._last_t

    @last_t.setter
    def last_t(self, value: float) -> None:
        self._last_t = value


@contextlib.contextmanager
def quiet_stderr(enabled: bool = True):
    """Silence the process's stderr (file descriptor 2) inside the block.

    For native libraries that write straight to the descriptor, out of reach of
    Python and ROS logging (MediaPipe/TFLite print a harmless warning every time
    their graph starts). Keep the block short: whatever this process writes to
    stderr meanwhile, from any thread and ROS logs included, is lost.
    """
    if not enabled:
        yield
        return
    sys.stderr.flush()
    saved = os.dup(2)
    devnull = os.open(os.devnull, os.O_WRONLY)
    os.dup2(devnull, 2)
    try:
        yield
    finally:
        os.dup2(saved, 2)
        os.close(devnull)
        os.close(saved)


def vec_to_str(v: Optional[np.ndarray], fmt: str = '.4f') -> str:
    """Format a numpy vector as a comma-separated string, or ``'?'``."""
    if v is None:
        return '?'
    return ', '.join(f'{x:{fmt}}' for x in v)


# MOVED here from utils/node_utils.py (Phase 2): a wall-clock profiler is
# observability, not perception-message construction.
import time  # noqa: E402


class PerfTimer:
    """Accumulates wall-clock timings for a set of named stages.

    Usage::

        perf = PerfTimer()
        with perf('tf'):
            ...
        print(perf.summary())   # 'tf=1.2ms  mask=3.4ms'
    """

    def __init__(self):
        self._ms: dict[str, float] = {}

    def __call__(self, key: str) -> '_TimerCtx':
        return _TimerCtx(self._ms, key)

    def set(self, key: str, ms: float) -> None:
        """Record a stage timed by the caller, in milliseconds.

        For the intervals a context manager cannot wrap — a blocking wait whose
        duration is the measurement, a span that starts in one thread's callback
        and ends in another's loop.
        """
        self._ms[key] = float(ms)

    def summary(self) -> str:
        return '  '.join(f'{k}={v:.1f}ms' for k, v in self._ms.items())


class _TimerCtx:
    """Context manager returned by PerfTimer.__call__."""

    def __init__(self, store: dict, key: str):
        self._s = store
        self._k = key

    def __enter__(self):
        self._t0 = time.perf_counter()
        return self

    def __exit__(self, *_):
        self._s[self._k] = (time.perf_counter() - self._t0) * 1000.0


def format_velocity_summary(
    qdot: np.ndarray,
    ratio: np.ndarray,
    bite: np.ndarray,
) -> str:
    """Compact per-joint velocity-saturation summary for one log line.

    Args:
        qdot: (n,) measured joint velocities [rad/s].
        ratio: (n,) ``|qdot| / qdot_max`` per joint.
        bite: (n,) True where the velocity bound tightened that joint's acceleration box.

    Returns:
        The worst joint (signed q̇ and ratio), all ratios in joint order, and an n-character bite mask (``X``).
    """
    k     = int(np.argmax(ratio))
    rats  = '/'.join(f'{r:.2f}' for r in ratio)
    mask  = ''.join('X' if b else '.' for b in bite)
    return (f'worst=j{k+1}:q̇={qdot[k]:+.2f}({ratio[k]:.2f}) '
            f'vrat=[{rats}] vbite={mask}')


# ── CBF episode diagnostic ───────────────────────────────────────────────────

def _zone_field(con, i: int, w_task, n_rot: int) -> str:
    """The ``zone=``/``nrot=`` fields, or '' when the ladder is off (the parsers in scripts/ split on ``key=``)."""
    k0r = getattr(con, 'k0_row', None)
    if k0r is None or w_task is None:
        return ''
    k1r = getattr(con, 'k1_row', None)
    zr = getattr(con, 'zone_row', None)
    name = '?'
    if zr is not None and i < len(zr):
        z = int(zr[i])
        if 0 <= z < len(ZONE_NAMES):
            name = ZONE_NAMES[z]
    k0i = float(k0r[i]) if i < len(k0r) else float('nan')
    k1i = float(k1r[i]) if (k1r is not None and i < len(k1r)) else float('nan')
    return (f'zone={name} k={k0i:.1f}/{k1i:.1f} task={float(w_task):.2f} '
            f'nrot={int(n_rot)} ')


def _iso_num(x) -> str:
    """A finite ISO quantity to 3 decimals, or ``inf`` (one spelling for log parsers)."""
    x = float(x)
    return 'inf' if x == float('inf') else f'{x:.3f}'


def _gov_field(gov) -> str:
    """The ``gov=<w>/<binding>:<margin>`` field (task weight, the term that set it, its raw margin: rad/s for ``vel``,
    dimensionless for ``sing``, metres for ``sc``; ``-`` = every margin full), or '' when the governor is off.
    """
    if gov is None:
        return ''
    i = {'vel': 0, 'sing': 1, 'sc': 2}.get(gov.binding)
    m = '' if i is None else f':{gov.margins[i]:+.3f}'
    return f'gov={gov.w:.2f}/{gov.binding}{m} '


def format_cbf_diag(*, now, con, rows, caps, h_qp, qdot, qdot_cbf,
                    qddot_safe, qddot_nom, qddot_real, slack, n_active_cps,
                    vel_ratio, vel_bite, slew_bite, cap_age,
                    w_task=None, iso_v_closing=0.0, iso_stop=0.0,
                    gov=None) -> str:
    """One compact line describing the whole constraint episode (formatting only, behind the caller's throttle).

    ``n_c`` rows in the QP / ``n_act`` rows VIOLATED (h̄ < 0) / ``d_min`` [m] closest OBSTACLE gap (not from h_bar,
    which mixes units) / ``link`` the argmin of h_bar, a label only.
    ``hdot`` [m/s] aᵀq̇ of that row, filtered (raw in brackets; equal for many ticks = a frozen q̇). ``h_qp`` [m/s²] its
    bound (negative = demanding retreat). ``hhold`` [m] recovery held back by the barrier smoothing.
    ``vobs`` [m/s] fastest approaching obstacle over ALL rows (``vobs_cp`` which one). ``vel[obs/rob/rel]`` [m/s] along
    this row's n̂: obstacle closing speed (as fed to the barrier), the robot's own separation speed, and their
    difference ḣ (rel ≥ 0 with a positive gap = under control).
    ``dnorm`` [rad/s²] ‖q̈_safe − q̈_nom‖. ``s[...]`` per-family slacks (``s[cap]`` > 0 is normal: the barrier overrules
    the retreat cap). ``d_sc`` closest self-collision gap, ``sigma`` σ_min of the EE Jacobian.
    ``capage`` [s] sensing age of the distance frame. ``vapp`` / ``hbrake`` velocity feedforward terms, ``outr``
    outrun ratio / lateral blend weight, ``zone`` rung, scheduled gains and surviving task fraction (``task`` climbs
    over zone_resume_s after the gap clears), ``nrot`` cumulative rotation-guard rejections, ``hlat`` latency
    tightening, ``w`` / ``wq`` slack weights of obstacle / joint-limit rows (``-`` = row not emitted).
    ``retreat`` / ``vlink`` [m/s] fastest separation / point speed vs its tightest cap. ``dq_rad`` / ``dq_ort`` the
    correction along / across the labelled row (large dq_ort = leaking into unconstrained joints). ``cart_rad``,
    ``qdd_cmd_rad`` / ``qdd_real_rad`` / ``trk_err`` commanded vs realised. ``slew`` joints on the slew edge,
    ``worst`` / ``vrat`` / ``vbite`` velocity saturation.
    """
    from franka_experiments.utils.cbf_state_rows import (
        G_CAP, G_OBS, G_PRED, G_QLIM, G_SC, G_SING, G_SPD)

    dq = qddot_safe - qddot_nom
    # The row the line is about: the tightest HARD row (a soft prediction row is
    # tighter than its own hard row by construction, and is not a barrier)
    i = int(np.argmin(np.where(con.group == G_PRED, np.inf, con.h_bar)))
    a_i = con.A[i]
    a_n = float(np.linalg.norm(a_i))
    a_hat = a_i / a_n if a_n > 1e-12 else a_i
    dq_rad = float(a_hat @ dq)
    dq_ort = float(np.linalg.norm(dq - dq_rad * a_hat))
    link_i = con.links[i] if i < len(con.links) else '?'

    # ── The three velocities of the row this line is about, in m/s ──────────
    # a_i is n̂ᵀJ_p with n̂ a unit vector, so aᵀq̇ IS the control point's speed
    # along the normal — no scaling needed, and the numbers are directly
    # comparable with d_min and with each other.
    v_rob_i = float(a_i @ qdot)                 # + = the robot is separating
    v_obs_i = float(con.v_obs[i]) if i < con.v_obs.size else 0.0
    v_rel_i = v_rob_i - v_obs_i                 # + = the gap is opening

    w_txt = ('-' if rows.diag_w is None or rows.diag_w.size == 0
             else '/'.join(f'{x:.2f}' for x in rows.diag_w))
    if rows.diag_wq is None or rows.diag_wq.size == 0:
        wq_txt = '-'
    else:
        q_lbls = [l for l, g in zip(con.links, con.group) if g == G_QLIM]
        wq_txt = '/'.join(f'{l}:{x:.2f}' for l, x in zip(q_lbls, rows.diag_wq))
    rtr, rtr_cap, spd, spd_cap = caps

    return (
        f'CBFDIAG t={now:.3f} n_c={con.A.shape[0]} n_act={n_active_cps} '
        f'd_min={con.d_obs_min:.3f} '
        f'link={link_i} hdot={float(a_i @ qdot_cbf):+.3f}'
        f'(raw{float(a_i @ qdot):+.3f}) h_qp={float(h_qp[i]):+.3f} '
        f'hhold={rows.diag_h_hold:.4f} vobs={rows.diag_v_obs:+.3f} '
        # Which control point reported the vobs maximum (vel[...] belongs to the d_min row); its own key so float()
        # parsers keep working. '-' when no row reported an approach.
        f'vobs_cp={getattr(rows, "diag_v_obs_link", "") or "-"} '
        # Cumulative count of control points whose closing-speed state was
        # discarded because their nearest obstacle changed identity. Outside
        # _zone_field on purpose: unlike nrot= this has nothing to do with the
        # zone ladder and must be visible whatever the flags.
        f'nid={int(getattr(rows, "diag_ident_reset", 0))} '
        f'vel[obs/rob/rel]={v_obs_i:+.3f}/{v_rob_i:+.3f}/{v_rel_i:+.3f} '
        f'dnorm={float(np.linalg.norm(dq)):.3f} '
        f's[obs/sc/qlim/sing/cap/spd]={slack[G_OBS]:.3f}/{slack[G_SC]:.3f}/'
        f'{slack[G_QLIM]:.3f}/{slack[G_SING]:.3f}/{slack[G_CAP]:.3f}/'
        f'{slack[G_SPD]:.3f} '
        f'd_sc={con.d_sc_min:.3f} sigma={rows.diag_sigma:.3f} '
        f'capage={cap_age:.3f} '
        f'vapp={rows.diag_vapp:.3f} hbrake={rows.diag_hbrake:.4f} '
        # hunc: tightening from the tracker's admitted uncertainty; esc: largest evasion urgency in [0, 1] (1.0 = the
        # closing rate cannot be nulled before contact). 0 with their flags off.
        f'hunc={getattr(rows, "diag_hunc", 0.0):.4f} '
        f'esc={getattr(rows, "diag_esc_w", 0.0):.2f} '
        f'outr={getattr(rows, "diag_outrun_r", 0.0):.2f}/{getattr(rows, "diag_outrun_w", 0.0):.2f} '
        f'hlat={getattr(rows, "diag_hlat", 0.0):.4f} '
        # enable_sensor_range_uncertainty: largest tightening bought by the
        # depth SENSOR's own range noise — independent of hunc (tracker
        # covariance) and hlat (latency prediction), see cbf_state_rows.
        # sensor_range_uncertainty. 0.0000 with the flag off.
        f'hrng={getattr(rows, "diag_hrng", 0.0):.4f} '
        # enable_velocity_standoff: largest speed-proportional standoff [m].
        f'hstd={getattr(rows, "diag_hstand", 0.0):.4f} '
        # enable_human_prediction: largest shift + margin of a soft prediction row
        # [m], and the slack the QP paid on that family (a price, not a violation).
        f'hpred={getattr(rows, "diag_hpred", 0.0):.4f} '
        f's_pred={slack[G_PRED]:.3f} '
        # obstacle_velocity_fast_trust: rows whose young track passed the
        # fast-track test this rebuild. 0 with the flag off.
        f'fast={getattr(rows, "diag_fast", 0)} '
        # enable_vobs_in_hdot: largest-magnitude n̂ᵀv_track put into ḣ, and on
        # how many rows. +0.000/0 with the flag off.
        f'vhd={getattr(rows, "diag_vobs_hdot", 0.0):+.3f}/'
        f'{int(getattr(rows, "diag_vobs_hdot_n", 0))} '
        # ISO layer: sp [m] separation the worst control point needs (sp > d_min = bound crossed), vcap [m/s] tightest
        # SSM cap (inf with the rows off), vcls [m/s] fastest closing speed (vcls > vcap trips the monitor), isostop.
        f'sp={_iso_num(getattr(rows, "diag_ssm_sp", 0.0))} '
        f'vcap={_iso_num(getattr(rows, "diag_ssm_cap", float("inf")))} '
        f'vcls={_iso_num(iso_v_closing)} '
        f'isostop={int(iso_stop)} '
        + _zone_field(con, i, w_task, getattr(rows, 'diag_rot_reject', 0))
        + _gov_field(gov) +
        f'w=[{w_txt}] wq=[{wq_txt}] '
        f'retreat={rtr:+.3f}/{rtr_cap:.3f} vlink={spd:+.3f}/{spd_cap:.3f} '
        f'dq_rad={dq_rad:+.3f} dq_ort={dq_ort:.3f} '
        f'cart_rad={float(a_i @ dq):+.3f} '
        f'qdd_cmd_rad={float(a_i @ qddot_safe):+.3f} '
        f'qdd_real_rad={float(a_i @ qddot_real):+.3f} '
        f'trk_err={float(np.linalg.norm(qddot_safe - qddot_real)):.3f} '
        f'slew={"".join("X" if b else "." for b in slew_bite)} '
        f'| {format_velocity_summary(qdot, vel_ratio, vel_bite)}')


def format_mpc_summary(diags, fallbacks: int = 0) -> str:
    """One readable line summarising the MPC solves of the last period (~1 s).

    ``diags`` are the ``MPCDiagnostics`` collected since the previous line, ``fallbacks``
    the cycles in which the node published something other than a fresh plan (the
    previous plan or the brake). The full per-solve data goes to the CSV through
    /mpc/diagnostics (human_logging); this line is for watching a run live:

        MPC 20 solves, 0 failed, 0 fallback | solve 0.35 ms median, 1.02 max, 58 it max
            | human: 6 rows, 2 binding, clearance +0.031 m, slack 0.000 m | q̈ at box 3%
            | q̈ step max 0.42, plan change max 0.80 rad/s²

    clearance is the smallest margin of the linearised distance over d_safe + δ + m(τ)
    along the horizon (negative: the plan leans on slack). q̈ step is |u_0 − u_prev|∞, the jump of the
    command between ticks; plan change |U − Ū|∞, how far the plan left the previous one. Failed solves add the
    status of the last one.
    """
    if not diags:
        return 'MPC no solves'
    solved = [d for d in diags if d.solved]
    times = np.array([d.solve_time_ms for d in diags])
    parts = [f'MPC {len(diags)} solves, {len(diags) - len(solved)} failed, {fallbacks} fallback',
             f'solve {np.median(times):.2f} ms median, {times.max():.2f} max, '
             f'{max(d.iterations for d in diags)} it max']
    with_rows = [d for d in solved if d.human_rows]
    if with_rows:
        parts.append(f'human: {max(d.human_rows for d in with_rows)} rows, '
                     f'{max(d.human_binding for d in with_rows)} binding, '
                     f'clearance {min(d.human_clearance for d in with_rows):+.3f} m, '
                     f'slack {max(d.max_slack for d in with_rows):.3f} m')
    elif solved:
        parts.append('human: none')
    if solved:
        parts.append(f'q̈ at box {100.0 * np.mean([d.accel_saturation for d in solved]):.0f}%')
        steps = [d.input_step for d in solved if np.isfinite(d.input_step)]
        if steps:
            changes = [d.plan_change for d in solved if np.isfinite(d.plan_change)]
            parts.append(f'q̈ step max {max(steps):.2f}, plan change max {max(changes):.2f} rad/s²')
    failed = [d for d in diags if not d.solved]
    if failed:
        parts.append(f'last failure: {failed[-1].status}')
    return ' | '.join(parts)
