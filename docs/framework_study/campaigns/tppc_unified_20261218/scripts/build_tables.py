#!/usr/bin/env python3
"""TPPC unified campaign: comparison tables (HOST). Reads metrics/<ID>.json, analysis/<ID>_encgeo.json,
analysis/<ID>_{tppc,circ}.json and analysis/verify_cells.json; writes analysis/tables.md and analysis/summary.csv.
usage: python3 -I build_tables.py
"""
import csv, json, os

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
A = os.path.join(DOC, 'analysis')
ORDER = ['B', 'V0', 'V1', 'V2', 'V3', 'V4', 'V5']
NAME = {'B': 'B (HOCBF only)', 'V0': 'V0 v0 bias', 'V1': 'V1 v1 (hist.)', 'V2': 'V2 v2 (hist.)', 'V3': 'V3 v3 row',
        'V4': 'V4 v4 objective', 'V5': 'V5 v5 task row'}
ID = {('B', 'S1'): 'B01', ('B', 'M1'): 'B02'}
for c in ORDER[1:]:
    ID[(c, 'S1')], ID[(c, 'M1')] = c[0] + c[1] + '01' if c != 'V0' else 'V001', c[0] + c[1] + '02' if c != 'V0' else 'V002'


def load(p):
    p = os.path.join(DOC, p)
    return json.load(open(p)) if os.path.exists(p) else None


def f(x, d=3, pct=False):
    if x is None or (isinstance(x, float) and x != x):
        return '–'
    return f'{100 * x:.0f} %' if pct else (f'{x:.{d}f}' if isinstance(x, float) else str(x))


def geo_summary(g):
    """Encounter geometry: passes, base-side passes, max toward-base depth, total free arc skipped, chords."""
    if not g:
        return {}
    return dict(n=len(g), passed=sum(1 for e in g if e.get('passed')),
                base_side=sum(1 for e in g if e.get('passed') and 'base' in str(e.get('pass_side', ''))),
                in_max=max((e.get('in_max') or 0.0) for e in g),
                arc_skip=sum(max(0.0, e.get('arc_skip') or 0.0) for e in g),
                chords=sum(1 for e in g if e.get('chord')))


rows = []
for sk in ('S1', 'M1'):
    for c in ORDER:
        i = ID[(c, sk)]
        m = load(f'metrics/{i}.json')
        if m is None:
            continue
        g = geo_summary(load(f'analysis/{i}_encgeo.json'))
        s, t, ci, q, a = m['safety'], m['tracking'], m['circumvention'], m['qp'], m['accel']
        tp = load(f'analysis/{i}_tppc.json'); cc = load(f'analysis/{i}_circ.json')
        r = dict(scenario=sk, config=c, exp_id=i, min_gap=s['min_gap'], t_below=s['t_below'], viol_depth=s['viol_depth'],
                 viol_int=s['viol_int'], contacts=s['contacts'], perc_err_opt=s['perc_err_max_optimistic'],
                 sc_min=s['sc_min'], sigma_min=s['sigma_min'], qlim_margin=s['qlim_margin'], reflex=s['reflex_verdict'],
                 cont_rms=t['cont_rms'], cont_max=t['cont_max'], track_rms=t['track_rms'], on5=t['on_frac'],
                 prog=t['prog_ratio'], coverage=t['coverage'], laps_on=t['on_path_laps'],
                 rejoin_mean=t['rejoin_mean'], rejoin_max=t['rejoin_max'],
                 n_ob=ci['n_obstructing'], n_circ=ci['n_circumvention'], n_stop=ci['n_stop'], n_retreat=ci['n_retreat'],
                 n_shortcut=ci['n_shortcut'], n_unsafe=ci['n_unsafe'], n_partial=ci['n_partial'],
                 n_censored=ci['n_censored'], depth_max=ci['retreat_depth_max'], retreat_s=ci['retreat_s'],
                 unnec_retreat_s=ci['unnec_retreat_s'], tan_share=ci['tan_share_mean'], enc_prog=ci['enc_prog_mean'],
                 geo_passed=g.get('passed'), geo_base_side=g.get('base_side'), geo_in_max=g.get('in_max'),
                 geo_arc_skip=g.get('arc_skip'), geo_chords=g.get('chords'),
                 qp_hz=m['qp_hz'], full=q['full_frac'], fallback=q['fallback_ticks'], solve_p50=q['solve_ms_p50'],
                 solve_p99=q['solve_ms_p99'], rows_mean=q['rows_mean'], rows_max=q['rows_max'],
                 slack_obs_max=q['slack_max_obs'], slack_obs_frac=q['slack_active_frac_obs'],
                 jerk_p50=a['jerk_p50'], jerk_p99=a['jerk_p99'], acc_err_rms=a['acc_exec_err_rms'],
                 tppc_active=(m.get('tppc') or {}).get('active_frac'))
        if cc:
            S = cc['summary']
            r.update(circ_active=S['active_frac'], circ_resid_med=S['resid']['median'],
                     circ_nom_below=S['nominal_below_demand_frac'], circ_out_below=S['output_below_demand_frac'],
                     circ_binding=S['binding_frac'], circ_sc_max=S['s_c']['max'], circ_base_cos_gt05=S['base_cos_gt05_frac'],
                     circ_task_cos_med=S['task_cos']['median'], circ_flips=S['flips'], circ_src=S['src_share'],
                     circ_nom_opp=S['nominal_opposes_t_frac'])
            pr = [p for p in cc['paired'] if p['eff_ratio'] is not None]
            r.update(paired_n=len(cc['paired']), paired_ratio_med=(sorted(p['eff_ratio'] for p in pr)[len(pr) // 2]
                                                                    if pr else None),
                     paired_already_met=sum(p['already_met_by_hocbf'] for p in cc['paired']))
        if tp:
            r.update(v0_c_ratio_med=tp['decomposition']['c_ratio']['median'],
                     v0_paired_med=(sorted(p['eff_ratio_t'] for p in tp['paired'])[len(tp['paired']) // 2]
                                    if tp['paired'] else None))
        rows.append(r)

keys = sorted({k for r in rows for k in r}, key=lambda k: list(rows[0].keys()).index(k) if k in rows[0] else 999)
with open(os.path.join(A, 'summary.csv'), 'w', newline='') as fh:
    w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)

L = []
for sk in ('S1', 'M1'):
    R = [r for r in rows if r['scenario'] == sk]
    L.append(f'### {sk}: safety (truth)\n')
    L.append('| config | min gap [m] | t < d_safe [s] | max viol [mm] | contacts | perception optimism max [m] | self-coll. min [m] | σ_min | q-limit margin [rad] | reflex |')
    L.append('|---|---|---|---|---|---|---|---|---|---|')
    for r in R:
        L.append(f"| {NAME[r['config']]} | {f(r['min_gap'])} | {f(r['t_below'], 2)} | {f(1e3 * r['viol_depth'], 1)} | {r['contacts']} | "
                 f"{f(r['perc_err_opt'])} | {f(r['sc_min'])} | {f(r['sigma_min'])} | {f(r['qlim_margin'])} | {r['reflex']} |")
    L.append(f'\n### {sk}: task preservation\n')
    L.append('| config | contour RMS / max [m] | within 5 cm | on-path progress ratio | coverage | on-path laps | rejoin mean / max [s] | time-indexed RMS [m] |')
    L.append('|---|---|---|---|---|---|---|---|')
    for r in R:
        L.append(f"| {NAME[r['config']]} | {f(r['cont_rms'])} / {f(r['cont_max'])} | {f(r['on5'], pct=True)} | {f(r['prog'], 2)} | "
                 f"{f(r['coverage'], pct=True)} | {f(r['laps_on'], 2)} | {f(r['rejoin_mean'], 2)} / {f(r['rejoin_max'], 2)} | {f(r['track_rms'])} |")
    L.append(f'\n### {sk}: circumvention (classifier + geometry)\n')
    L.append('| config | obstructing enc. | circ / stop / retreat / shortcut / unsafe / partial | passed (geometry) | of which base side | max depth toward base [m] | free arc skipped [°] | tangential share | encounter progress |')
    L.append('|---|---|---|---|---|---|---|---|---|')
    for r in R:
        L.append(f"| {NAME[r['config']]} | {r['n_ob']} | {r['n_circ']} / {r['n_stop']} / {r['n_retreat']} / {r['n_shortcut']} / {r['n_unsafe']} / {r['n_partial']} | "
                 f"{f(r['geo_passed'])} | {f(r['geo_base_side'])} | {f(r['geo_in_max'], 2)} | {f(r['geo_arc_skip'], 0)} | {f(r['tan_share'], 2)} | {f(r['enc_prog'], 2)} |")
    L.append(f'\n### {sk}: QP and command\n')
    L.append('| config | QP Hz | full solve | fallback ticks | solve ms p50 / p99 | rows mean / max | obstacle slack max / active | jerk p50 / p99 | req−exec acc RMS |')
    L.append('|---|---|---|---|---|---|---|---|---|')
    for r in R:
        L.append(f"| {NAME[r['config']]} | {f(r['qp_hz'], 1)} | {f(r['full'], pct=True)} | {r['fallback']} | {f(r['solve_p50'], 2)} / {f(r['solve_p99'], 2)} | "
                 f"{f(r['rows_mean'], 1)} / {r['rows_max']} | {f(r['slack_obs_max'], 2)} / {f(r['slack_obs_frac'], pct=True)} | "
                 f"{f(r['jerk_p50'], 1)} / {f(r['jerk_p99'], 0)} | {f(r['acc_err_rms'], 2)} |")
    L.append('')
open(os.path.join(A, 'tables.md'), 'w').write('\n'.join(L) + '\n')
print(os.path.join(A, 'tables.md'))
