#!/usr/bin/env python3
"""Link Speed Cap ablation: REF (E0) vs REF_NO_LINK_SPEED per scenario, with the run-to-run spread of REF.
Runs on the HOST. usage: python3 -I compare_ls.py -> analysis/compare.md

Spread delta = |REF repeat - E0|, REF repeat = the TPPC campaign's T cells (P02 S1, P04 M1: REF + per-tick study
log, same build). A L - E0 difference smaller than delta is not interpreted (plan section 'interpretation').
"""
import json, os

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TP = os.path.join(DOC, '..', 'tppc_on_off_20261218', 'metrics')
PAIRS = {'S1': ('R01', 'L01', 'P02'), 'M1': ('R02', 'L02', 'P04')}
ROWS = [
    ('min truth clearance [m]', 'safety', 'min_gap', '{:.3f}'),
    ('time below d_safe [s]', 'safety', 't_below', '{:.2f}'),
    ('max violation [m]', 'safety', 'viol_depth', '{:.4f}'),
    ('integrated violation [m·s]', 'safety', 'viol_int', '{:.4f}'),
    ('contacts', 'safety', 'contacts', '{:d}'),
    ('min self-collision clearance [m]', 'safety', 'sc_min', '{:.3f}'),
    ('min singular value', 'safety', 'sigma_min', '{:.3f}'),
    ('min joint-limit margin [rad]', 'safety', 'qlim_margin', '{:.3f}'),
    ('reflex verdict', 'safety', 'reflex_verdict', '{}'),
    ('reflex trips', 'safety', 'reflex_trips', '{:d}'),
    ('perceived min clearance [m]', 'safety', 'perc_min', '{:.3f}'),
    ('RMS distance to path [m]', 'tracking', 'cont_rms', '{:.3f}'),
    ('max distance to path [m]', 'tracking', 'cont_max', '{:.3f}'),
    ('within 5 cm of path', 'tracking', 'on_frac', '{:.1%}'),
    ('on-path forward progress (fraction of nominal)', 'tracking', 'prog_ratio', '{:.3f}'),
    ('coverage', 'tracking', 'coverage', '{:.2f}'),
    ('on-path laps', 'tracking', 'on_path_laps', '{:.2f}'),
    ('rejoin mean [s]', 'tracking', 'rejoin_mean', '{:.2f}'),
    ('rejoin max [s]', 'tracking', 'rejoin_max', '{:.2f}'),
    ('time-tracking RMS [m]', 'tracking', 'track_rms', '{:.3f}'),
    ('max inward retreat in encounters [m]', 'circumvention', 'retreat_depth_max', '{:.3f}'),
    ('unnecessary retreat max [m]', 'circumvention', 'unnec_retreat_max', '{:.3f}'),
    ('unnecessary retreat duration [s]', 'circumvention', 'unnec_retreat_s', '{:.2f}'),
    ('obstructing encounters', 'circumvention', 'n_obstructing', '{:d}'),
    ('circumvention / retreat / stop / shortcut / unsafe', 'circumvention', None, ''),
    ('tangential share near obstacle', 'circumvention', 'tan_share_mean', '{:.2f}'),
    ('encounter progress', 'circumvention', 'enc_prog_mean', '{:.2f}'),
    ('QP full solve', 'qp', 'full_frac', '{:.1%}'),
    ('fallback ticks', 'qp', 'fallback_ticks', '{:d}'),
    ('QP rows mean / max', 'qp', ('rows_mean', 'rows_max'), '{:.1f}'),
    ('obstacle rows mean', 'qp', 'rows_mean_obs', '{:.1f}'),
    ('link-speed rows mean', 'qp', 'rows_mean_spd', '{:.2f}'),
    ('solve time p50 / p99 [ms]', 'qp', ('solve_ms_p50', 'solve_ms_p99'), '{:.2f}'),
    ('QP rate [Hz]', None, 'qp_hz', '{:.1f}'),
    ('obstacle slack max', 'qp', 'slack_max_obs', '{:.2f}'),
    ('obstacle slack active', 'qp', 'slack_active_frac_obs', '{:.1%}'),
    ('link-speed slack max', 'qp', 'slack_max_spd', '{:.2f}'),
    ('requested accel max [rad/s²]', 'accel', 'acc_req_max', '{:.2f}'),
    ('requested accel RMS [rad/s²]', 'accel', 'acc_req_rms', '{:.2f}'),
    ('requested − executed accel RMS / p99', 'accel', ('acc_exec_err_rms', 'acc_exec_err_p99'), '{:.2f}'),
    ('jerk p50 / p99 [rad/s³]', 'accel', ('jerk_p50', 'jerk_p99'), '{:.0f}'),
    ('slew step p99 / max', 'accel', ('slew_step_p99', 'slew_step_max'), '{:.2f}'),
    ('controller rate clips', 'safety', 'rate_clips', '{:d}'),
    ('TPPC active (w > 0.05)', 'tppc', 'active_frac', '{:.1%}'),
]


def load(e):
    for d in (os.path.join(DOC, 'metrics'), TP):
        p = os.path.join(d, f'{e}.json')
        if os.path.exists(p):
            return json.load(open(p))


def get(M, sec, key):
    S = M if sec is None else M.get(sec, {})
    return S.get(key)


def fmt(f, v):
    if v is None:
        return '–'
    if '{:d}' in f:
        return str(int(v))
    return f.format(v)


num = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)
out = []
for sk, (r, l, rr) in PAIRS.items():
    R, L, RR = load(r), load(l), load(rr)
    out.append(f'## {sk} (REF = {r} = E0 cell, NO_LINK_SPEED = {l}, REF repeat = {rr} of tppc_on_off_20261218)\n')
    out.append('| metric | REF (cap ON) | NO_LINK_SPEED (cap OFF) | OFF − ON | (OFF − ON)/ON | REF repeat | '
               'spread \\|repeat − REF\\| | beyond spread? |')
    out.append('|---|---|---|---|---|---|---|---|')
    for lab, sec, key, f in ROWS:
        if key is None:
            c = lambda M: '/'.join(str(M['circumvention'][k]) for k in ('n_circumvention', 'n_retreat', 'n_stop',
                                                                       'n_shortcut', 'n_unsafe'))
            out.append(f'| {lab} | {c(R)} | {c(L)} | | | {c(RR)} | | |'); continue
        if isinstance(key, tuple):
            g = lambda M: ' / '.join(fmt(f, get(M, sec, k)) for k in key)
            out.append(f'| {lab} | {g(R)} | {g(L)} | | | {g(RR)} | | |'); continue
        vr, vl, vrr = get(R, sec, key), get(L, sec, key), get(RR, sec, key)
        if not (num(vr) and num(vl)):
            out.append(f'| {lab} | {fmt(f, vr)} | {fmt(f, vl)} | | | {fmt(f, vrr)} | | |'); continue
        d = vl - vr
        pc = f'{d / vr:+.0%}' if (abs(vr) > 1e-9 and '%' not in f) else ''
        sp = abs(vrr - vr) if num(vrr) else None
        bey = '' if sp is None else ('yes' if abs(d) > sp and abs(d) > 1e-9 else 'no')
        fd = f.replace('{:', '{:+') if '{:d}' not in f else f
        out.append(f'| {lab} | {fmt(f, vr)} | {fmt(f, vl)} | {fmt(fd, d)} | {pc} | {fmt(f, vrr)} | '
                   f'{fmt(f, sp) if sp is not None else "–"} | {bey} |')
    out.append('')
os.makedirs(os.path.join(DOC, 'analysis'), exist_ok=True)
open(os.path.join(DOC, 'analysis', 'compare.md'), 'w').write('\n'.join(out))
print('\n'.join(out))
