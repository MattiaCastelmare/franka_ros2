"""Opt-in computational optimisations of cbf_safety_filter (experiment/cbf-reactivity, 2026-12-01).

``compute_opts`` (fr3_control.yaml, default ``''``) is a comma-separated subset of the tokens below,
or ``all``. Every optimisation is meant to leave the filter's mathematics unchanged; the empty
default runs the historical code paths, byte for byte. Profiling and ranking:
``~/franka_baseline_evidence/cbf_reactivity/profiling_p24piece_20261201/README.md`` §5 (F-8-135).

* ``o2`` — P2 lexicographic stage A skipped when a certificate proves its optimum is zero slack:
  a q̈ inside the stage-A box (clip(target) or the previous command) that satisfies every
  normalised barrier row exactly. Stage B then gets the exact zero-slack bound the formulation
  defines. Inactive with torque-rate rows (P3).
* ``o3`` — P2 QP capacity sized to the row count (bucketed, grows at once, shrinks after a dwell);
  padded rows are inert (â = 0, l = −∞, u = +∞, ŝ ∈ [0, 0]).
* ``o5`` — exact rewrites of the rebuild's per-row hot spots: the 72-direction search of
  ``evasion_direction.lateral_direction`` scored in one array operation (same candidates, same
  sequential selection rule) and the obstacle-velocity median taken by sorting (same value).
* ``o6`` — Pinocchio frame quantities (frame Jacobian, its time variation, frame angular velocity)
  cached per frame between two ``CBFKinematics.update`` calls; the point arithmetic is unchanged.
* ``o7`` — ``tangential_bias`` evaluated over all engaged rows at once (same map; summation order
  may differ in the last bits).
* ``o8`` — P2 OSQP matrix values (A, P) passed to ``update`` only when they changed.
* ``o9`` — the control output is published right after the solve; residual diagnostics, the
  governor diagnostic row, /cbf_status and the report follow. The per-tick "solve > 5 ms" info line
  is rate-limited to one per second (the every-100-ticks line is unchanged).
"""
from __future__ import annotations

VALID = ('o2', 'o3', 'o5', 'o6', 'o7', 'o8', 'o9')


def parse_compute_opts(spec) -> frozenset:
    """``'o2, o7'`` -> ``frozenset({'o2', 'o7'})``; ``'all'`` -> every token; ``''`` -> empty.

    Unknown tokens raise ``ValueError`` (a misspelt optimisation must not read as a live one).
    """
    s = str(spec or '').strip().lower()
    if not s:
        return frozenset()
    toks = [t.strip() for t in s.replace(';', ',').split(',') if t.strip()]
    if 'all' in toks:
        if len(toks) > 1:
            raise ValueError(f'compute_opts={spec!r}: "all" cannot be combined with other tokens')
        return frozenset(VALID)
    bad = sorted(set(toks) - set(VALID))
    if bad:
        raise ValueError(f'compute_opts={spec!r}: unknown token(s) {bad}; accepted: {", ".join(VALID)}, all')
    return frozenset(toks)
