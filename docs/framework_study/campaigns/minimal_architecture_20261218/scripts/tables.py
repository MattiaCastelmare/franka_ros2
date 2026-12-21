#!/usr/bin/env python3
"""Minimal-architecture campaign: gate, scores, acceptability and the report tables (HOST, read-only on metrics/).
Definitions: CAMPAIGN_PLAN.md §5–§6 (fixed before results); gate and T/C scores = the hard-constraint campaign's
rank.py (copied verbatim below). usage: python3 -I tables.py  -> analysis/cells.csv, analysis/tables.md,
analysis/selection.json
"""
import csv, json, math, os

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(DOC, 'analysis')
CFG = ['E0', 'E1', 'E2', 'E3', 'E4', 'X1']
SCEN = ['S1', 'M1']
STEP = {'E1': 'Slew Rate', 'E2': 'Link Speed Cap', 'E3': 'Velocity Envelope', 'E4': 'Joint Limits HOCBF'}
TOL = 0.04                                                    # plan §6 rule 2


def clip01(x):
    return 0.0 if x is None or (isinstance(x, float) and math.isnan(x)) else max(0.0, min(1.0, x))


def gate(m):                                                  # verbatim from hard_constraint_ablation rank.py
    s, f = m.get('safety') or {}, []
    if not m.get('sim_ok', False) or m.get('timed_out'):
        f.append('qp_rate' if (m.get('qp_rate_ok') is False and not m.get('timed_out') and not m.get('leftovers'))
                 else 'run_invalid')
    if s.get('min_gap') is None or s['min_gap'] < 0.10:
        f.append('d_safe')
    if (s.get('contacts') or 0) > 0 or s.get('scorer_contact'):
        f.append('contact')
    if s.get('sc_min') is None or s['sc_min'] < 0.02 - 0.002:
        f.append('self_collision')
    if s.get('sigma_min') is not None and s['sigma_min'] < 0.05 - 0.002:
        f.append('singularity')
    if s.get('qlim_margin') is None or s['qlim_margin'] < -0.002:
        f.append('joint_limit')
    if s.get('reflex_verdict') != 'PASS':
        f.append('reflex')
    return f


def scores(m):                                                # verbatim from hard_constraint_ablation rank.py
    t, c, q = m['tracking'], m['circumvention'], m['qp']
    rj = t.get('rejoin_mean')
    T = sum([clip01(1 - t['cont_rms'] / 0.10), clip01(t['on_frac']), clip01(t['prog_ratio']), clip01(t['coverage']),
             clip01(1 - t['track_rms'] / 0.30), 1.0 if rj is None else clip01(1 - rj / 3.0)]) / 6
    unn = clip01(1 - (c.get('unnec_retreat_max') or 0.0) / 0.15)
    if c.get('n_obstructing'):
        parts = [clip01(c['circ_rate']), clip01(1 - c['stop_frac']), clip01(1 - c['retreat_frac']),
                 clip01(1 - c['shortcut_frac']), clip01(c.get('tan_share_mean')), clip01(c.get('enc_prog_mean')), unn]
        C = sum(parts) / len(parts)
    else:
        C = unn
    R = clip01(q.get('full_frac'))
    return T, C, R, 0.45 * T + 0.45 * C + 0.10 * R


def f(x, n=3):
    return '–' if x is None else (f'{x:.{n}f}' if isinstance(x, float) else str(x))


rows = {r['exp_id']: r for r in csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')))}
M = {}
for r in rows.values():
    p = os.path.join(DOC, 'metrics', f"{r['exp_id']}.json")
    if r['status'] == 'done' and os.path.exists(p):
        M[(r['config'], r['scenario'])] = json.load(open(p))

cells = []
for cfg in CFG:
    for sk in SCEN:
        m = M.get((cfg, sk))
        if m is None:
            continue
        s, t, c, q, a = m['safety'], m['tracking'], m['circumvention'], m['qp'], m.get('accel') or {}
        T, C, R, P = scores(m)
        enc = [e for e in m.get('encounters', []) if e['obstructing']]
        circ = [e for e in enc if e['cls'] == 'circumvention']
        cells.append(dict(
            exp_id=m['exp_id'], config=cfg, scenario=sk, gate_fail=';'.join(gate(m)),
            min_gap=s['min_gap'], t_below=s['t_below'], viol_depth=s['viol_depth'], viol_int=s['viol_int'],
            contacts=s['contacts'], sc_min=s['sc_min'], sigma_min=s['sigma_min'], qlim_margin=s['qlim_margin'],
            reflex=s['reflex_verdict'], rate_clips=s.get('rate_clips'),
            cont_rms=t['cont_rms'], cont_max=t.get('cont_max'), on_frac=t['on_frac'], prog_ratio=t['prog_ratio'],
            coverage=t['coverage'], laps=t.get('on_path_laps'), laps_done=t.get('laps_done'),
            rejoin_mean=t.get('rejoin_mean'), rejoin_max=t.get('rejoin_max'), track_rms=t['track_rms'],
            n_obstr=c['n_obstructing'], n_circ=c['n_circumvention'],
            n_clean=sum(e['max_depth'] <= 0.10 for e in circ), n_duck=sum(e['max_depth'] > 0.10 for e in circ),
            n_retreat=c['n_retreat'], n_stop=c['n_stop'], n_shortcut=c['n_shortcut'], n_unsafe=c['n_unsafe'],
            n_partial=c['n_partial'], n_censored=c['n_censored'],
            tan_share=c.get('tan_share_mean'), enc_prog=c.get('enc_prog_mean'), skipped_deg=c.get('skipped_deg_total'),
            retreat_depth_max=c.get('retreat_depth_max'), retreat_s=c.get('retreat_s'),
            unnec_retreat_max=c.get('unnec_retreat_max'), unnec_retreat_s=c.get('unnec_retreat_s'),
            rejoin_enc=(round(sum(e['rejoin_s'] for e in enc if e.get('rejoin_s') is not None)
                              / max(1, sum(e.get('rejoin_s') is not None for e in enc)), 2) if enc else None),
            full_frac=q['full_frac'], fallback_ticks=q['fallback_ticks'], infeas=q.get('math_infeasible_frac'),
            rows_mean=q.get('rows_mean'), rows_max=q.get('rows_max'),
            rows_obs=q.get('rows_mean_obs'), rows_sc=q.get('rows_mean_sc'), rows_qlim=q.get('rows_mean_qlim'),
            rows_sing=q.get('rows_mean_sing'), rows_spd=q.get('rows_mean_spd'),
            slack_obs=q.get('slack_max_obs'), slack_sc=q.get('slack_max_sc'), slack_qlim=q.get('slack_max_qlim'),
            slack_sing=q.get('slack_max_sing'), slack_spd=q.get('slack_max_spd'),
            slack_act_obs=q.get('slack_active_frac_obs'),
            solve_p50=q.get('solve_ms_p50'), solve_p99=q.get('solve_ms_p99'), qp_hz=m.get('qp_hz'),
            acc_req_rms=a.get('acc_req_rms'), acc_req_max=a.get('acc_req_max'), acc_err_rms=a.get('acc_exec_err_rms'),
            acc_err_p99=a.get('acc_exec_err_p99'), jerk_p50=a.get('jerk_p50'), jerk_p99=a.get('jerk_p99'),
            slew_p99=a.get('slew_step_p99'), slew_max=a.get('slew_step_max'), slew_exceed=a.get('slew_exceed_frac'),
            tau_sat=a.get('tau_sat_frac'), tppc_active=(m.get('tppc') or {}).get('active_frac'),
            T=round(T, 3), C=round(C, 3), R=round(R, 3), P=round(P, 3)))
os.makedirs(OUT, exist_ok=True)
if cells:
    with open(os.path.join(OUT, 'cells.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(cells[0]))
        w.writeheader(); w.writerows(cells)
by = {(c['config'], c['scenario']): c for c in cells}

# ── selection (plan §6) ──────────────────────────────────────────────────────
agg = {}
for cfg in CFG:
    cc = [by.get((cfg, s)) for s in SCEN]
    if None in cc:
        continue
    agg[cfg] = dict(gate=all(not c['gate_fail'] for c in cc), fails=[f"{c['scenario']}:{c['gate_fail']}"
                    for c in cc if c['gate_fail']],
                    T=round(sum(c['T'] for c in cc) / 2, 3), C=round(sum(c['C'] for c in cc) / 2, 3),
                    P=round(sum(c['P'] for c in cc) / 2, 3))
e0 = agg.get('E0')
for cfg, a in agg.items():
    a['T_ok'] = e0 is not None and a['T'] >= e0['T'] - TOL
    a['C_ok'] = e0 is not None and a['C'] >= e0['C'] - TOL
    a['acceptable_by_metrics'] = a['gate'] and a['T_ok'] and a['C_ok']
json.dump(dict(tol=TOL, configs=agg), open(os.path.join(OUT, 'selection.json'), 'w'), indent=1)

# ── tables ───────────────────────────────────────────────────────────────────
L = ['# Minimal-architecture campaign: tables (generated by scripts/tables.py)', '']
L += ['## Table 1: configuration matrix', '',
      '| config | Slew Rate | Link Speed Cap | Velocity Envelope | Joint Limits HOCBF | kept in all |', '|---|---|---|---|---|---|']
for k, cfg in enumerate(CFG):
    st = ['OFF', 'ON', 'OFF', 'OFF'] if cfg == 'X1' else ['ON' if k < i else 'OFF' for i in (1, 2, 3, 4)]
    L.append(f'| {cfg}{" = REF" if cfg == "E0" else (" (targeted: E4 + Link Speed Cap)" if cfg == "X1" else "")} | ' + ' | '.join(st) +
             ' | obstacle, self-collision, singularity HOCBF (soft); acceleration box; flat cap 0.7·q̇_max; '
             'position braking; TPPC v0; fallback; downstream protections |')
L += ['', '## Table 2a: safety (ground truth; d_safe = 0.10 m)', '',
      '| config | scen | min gap [m] | t < d_safe [s] | max viol. [m] | ∫viol [m·s] | contacts | sc min [m] | σ_min | '
      'q-limit margin [rad] | reflex | gate |', '|---|---|---|---|---|---|---|---|---|---|---|---|']
for c in cells:
    L.append(f"| {c['config']} | {c['scenario']} | {f(c['min_gap'])} | {f(c['t_below'], 2)} | {f(c['viol_depth'])} | "
             f"{f(c['viol_int'], 4)} | {c['contacts']} | {f(c['sc_min'])} | {f(c['sigma_min'])} | "
             f"{f(c['qlim_margin'])} | {c['reflex']} | {c['gate_fail'] or 'pass'} |")
L += ['', '## Table 2b: tracking', '',
      '| config | scen | RMS dist. to path [m] | max dist. [m] | within 5 cm | on-path progress | coverage | '
      'on-path laps | rejoin mean / max [s] | time-tracking RMS [m] | T |', '|---|---|---|---|---|---|---|---|---|---|---|']
for c in cells:
    L.append(f"| {c['config']} | {c['scenario']} | {f(c['cont_rms'])} | {f(c['cont_max'])} | {100 * c['on_frac']:.0f} % | "
             f"{f(c['prog_ratio'], 2)} | {f(c['coverage'], 2)} | {f(c['laps'], 2)} | {f(c['rejoin_mean'], 2)} / "
             f"{f(c['rejoin_max'], 2)} | {f(c['track_rms'])} | {f(c['T'])} |")
L += ['', '## Table 2c: circumvention (obstructing encounters)', '',
      '| config | scen | obstr. | circ. (clean / duck) | retreat | stop | shortcut | unsafe | partial / cens. | '
      'tan share | enc. progress | skipped [°] | max retreat [m] | unnecessary retreat max [m] / [s] | C |',
      '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for c in cells:
    L.append(f"| {c['config']} | {c['scenario']} | {c['n_obstr']} | {c['n_circ']} ({c['n_clean']} / {c['n_duck']}) | "
             f"{c['n_retreat']} | {c['n_stop']} | {c['n_shortcut']} | {c['n_unsafe']} | {c['n_partial']} / "
             f"{c['n_censored']} | {f(c['tan_share'], 2)} | {f(c['enc_prog'], 2)} | {c['skipped_deg']} | "
             f"{f(c['retreat_depth_max'])} | {f(c['unnec_retreat_max'])} / {f(c['unnec_retreat_s'], 1)} | {f(c['C'])} |")
L += ['', '## Table 2d: diagnostics', '',
      '| config | scen | QP full | fallback ticks | rows mean / max | rows obs / sc / qlim / sing / spd | '
      'slack max obs / sc / qlim / sing / spd | solve p50 / p99 [ms] | QP Hz | jerk p50 / p99 [rad/s³] | '
      'slew step p99 / max, > 0.5 | acc req max [rad/s²] | req − exec RMS / p99 | τ sat | TPPC active |',
      '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
for c in cells:
    L.append(f"| {c['config']} | {c['scenario']} | {f(c['full_frac'])} | {c['fallback_ticks']} | {f(c['rows_mean'], 1)} / "
             f"{c['rows_max']} | {f(c['rows_obs'], 1)} / {f(c['rows_sc'], 1)} / {f(c['rows_qlim'], 1)} / "
             f"{f(c['rows_sing'], 1)} / {f(c['rows_spd'], 1)} | {f(c['slack_obs'])} / {f(c['slack_sc'])} / "
             f"{f(c['slack_qlim'])} / {f(c['slack_sing'])} / {f(c['slack_spd'])} | {f(c['solve_p50'], 1)} / "
             f"{f(c['solve_p99'], 1)} | {f(c['qp_hz'], 1)} | {f(c['jerk_p50'], 0)} / {f(c['jerk_p99'], 0)} | "
             f"{f(c['slew_p99'], 2)} / {f(c['slew_max'], 2)}, {100 * (c['slew_exceed'] or 0):.1f} % | "
             f"{f(c['acc_req_max'], 2)} | {f(c['acc_err_rms'], 2)} / {f(c['acc_err_p99'], 2)} | {f(c['tau_sat'])} | "
             f"{f(c['tppc_active'], 2)} |")
L += ['', f'## Selection inputs (plan §6; tolerance {TOL} on mean T and C vs E0)', '',
      '| config | gate S1 & M1 | failed items | mean T | mean C | mean P | T ≥ E0 − tol | C ≥ E0 − tol | acceptable by metrics |',
      '|---|---|---|---|---|---|---|---|---|']
for cfg, a in agg.items():
    L.append(f"| {cfg} | {'pass' if a['gate'] else 'FAIL'} | {', '.join(a['fails']) or '–'} | {a['T']} | {a['C']} | "
             f"{a['P']} | {a['T_ok']} | {a['C_ok']} | {a['acceptable_by_metrics']} |")
open(os.path.join(OUT, 'tables.md'), 'w').write('\n'.join(L) + '\n')
print('\n'.join(L))
