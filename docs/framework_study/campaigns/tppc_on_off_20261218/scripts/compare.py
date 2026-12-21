#!/usr/bin/env python3
"""TPPC ON vs OFF: Tables 2 and 3 (B vs T per scenario, with the run-to-run reference E0 vs T). Runs on the host.

usage: python3 -I compare.py  -> analysis/compare.md
"""
import json, os

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PAIRS = {'S1': ('P01', 'P02', 'R01'), 'M1': ('P03', 'P04', 'R02')}
ROWS = [  # (label, section, key, fmt, better: +1 higher, -1 lower, 0 neutral)
    ('min truth clearance [m]', 'safety', 'min_gap', '{:.3f}', 0),
    ('time below d_safe [s]', 'safety', 't_below', '{:.2f}', -1),
    ('max violation [m]', 'safety', 'viol_depth', '{:.3f}', -1),
    ('integrated violation [m·s]', 'safety', 'viol_int', '{:.4f}', -1),
    ('contacts', 'safety', 'contacts', '{:d}', -1),
    ('min self-collision clearance [m]', 'safety', 'sc_min', '{:.3f}', 0),
    ('RMS distance to path [m]', 'tracking', 'cont_rms', '{:.3f}', -1),
    ('max distance to path [m]', 'tracking', 'cont_max', '{:.3f}', -1),
    ('within 5 cm of path', 'tracking', 'on_frac', '{:.1%}', +1),
    ('on-path forward progress (fraction of nominal)', 'tracking', 'prog_ratio', '{:.3f}', +1),
    ('coverage', 'tracking', 'coverage', '{:.2f}', +1),
    ('on-path laps', 'tracking', 'on_path_laps', '{:.2f}', +1),
    ('rejoin mean [s]', 'tracking', 'rejoin_mean', '{:.2f}', -1),
    ('rejoin max [s]', 'tracking', 'rejoin_max', '{:.2f}', -1),
    ('time-tracking RMS [m]', 'tracking', 'track_rms', '{:.3f}', -1),
    ('max inward retreat in encounters [m]', 'circumvention', 'retreat_depth_max', '{:.3f}', -1),
    ('unnecessary retreat max [m]', 'circumvention', 'unnec_retreat_max', '{:.3f}', -1),
    ('unnecessary retreat duration [s]', 'circumvention', 'unnec_retreat_s', '{:.2f}', -1),
    ('obstructing encounters', 'circumvention', 'n_obstructing', '{:d}', 0),
    ('circumvention / retreat / stop / shortcut / unsafe', 'circumvention', None, '', 0),
    ('tangential share near obstacle', 'circumvention', 'tan_share_mean', '{:.2f}', +1),
    ('encounter progress', 'circumvention', 'enc_prog_mean', '{:.2f}', +1),
    ('skipped path [deg]', 'circumvention', 'skipped_deg_total', '{:d}', -1),
    ('QP full solve', 'qp', 'full_frac', '{:.1%}', +1),
    ('fallback ticks', 'qp', 'fallback_ticks', '{:d}', -1),
    ('obstacle slack max', 'qp', 'slack_max_obs', '{:.2f}', -1),
    ('obstacle slack active', 'qp', 'slack_active_frac_obs', '{:.1%}', -1),
    ('jerk p99 [rad/s³]', 'accel', 'jerk_p99', '{:.0f}', -1),
    ('TPPC active (w > 0.05)', 'tppc', 'active_frac', '{:.1%}', 0),
]


def load(e):
    p = os.path.join(DOC, 'metrics', f'{e}.json')
    return json.load(open(p)) if os.path.exists(p) else None


def fmt(f, v):
    if v is None:
        return '–'
    if '{:d}' in f:
        return str(int(v))
    return f.format(v)


out = []
for sk, (b, t, r) in PAIRS.items():
    B, T, R = load(b), load(t), load(r)
    if B is None or T is None:
        out.append(f'## {sk}: not available\n'); continue
    out.append(f'## {sk} (B = {b}, T = {t}, E0 = {r} = REF without the study log)\n')
    out.append('| metric | B: HOCBF only | T: HOCBF + TPPC | T − B | (T − B)/B | E0 (REF, earlier run) | \\|T − E0\\| |')
    out.append('|---|---|---|---|---|---|---|')
    for lab, sec, key, f, _ in ROWS:
        if key is None:
            c = lambda M: '/'.join(str(M['circumvention'][k]) for k in ('n_circumvention', 'n_retreat', 'n_stop',
                                                                       'n_shortcut', 'n_unsafe'))
            out.append(f'| {lab} | {c(B)} | {c(T)} | | | {c(R) if R else "–"} | |'); continue
        vb, vt = B.get(sec, {}).get(key), T.get(sec, {}).get(key)
        vr = R.get(sec, {}).get(key) if R else None
        d = (vt - vb) if (isinstance(vb, (int, float)) and isinstance(vt, (int, float))) else None
        pc = f'{d / vb:+.0%}' if (d is not None and vb not in (0, None) and abs(vb) > 1e-9 and '%' not in f) else ''
        dr = abs(vt - vr) if (isinstance(vr, (int, float)) and isinstance(vt, (int, float))) else None
        fd = f.replace('{:', '{:+') if d is not None and '{:d}' not in f else f
        out.append(f'| {lab} | {fmt(f, vb)} | {fmt(f, vt)} | {fmt(fd, d) if d is not None else "–"} | {pc} | '
                   f'{fmt(f, vr)} | {fmt(f, dr) if dr is not None else "–"} |')
    out.append('')
open(os.path.join(DOC, 'analysis', 'compare.md'), 'w').write('\n'.join(out))
print('\n'.join(out))
