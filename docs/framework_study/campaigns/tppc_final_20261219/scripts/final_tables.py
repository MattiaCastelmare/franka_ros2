#!/usr/bin/env python3
"""TPPC final campaign: result tables (markdown + CSV) from metrics/, analysis/. Runs on the HOST (python3 -I).

Reads, per matrix id (AS1 … PX1):
  metrics/<ID>.json                      hc_metrics (truth safety, tracking, QP, accel)
  analysis/<ID>_passage.json             side-neutral passage classes
  analysis/<ID>_circ.json  (R, P)        circulation diagnostics + paired fixed-state solves
  analysis/act/<CELL>.json               engagement timing (activation_analysis.py)
  analysis/kappa/<CELL>.json (R, P)      coupling κ
Writes analysis/final_tables.md and analysis/final_summary.csv.
"""
import csv, json, os, sys

DOC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
A = os.path.join(DOC, 'analysis')
ROWS = [r for r in csv.DictReader(open(os.path.join(DOC, 'EXPERIMENT_MATRIX.csv')))]
CELL = {}
for r in ROWS:
    c = r['cell']
    if not c:
        continue
    CELL[r['exp_id']] = c


def j(p):
    return json.load(open(p)) if os.path.exists(p) else None


def cell_dirname(exp_id):
    """the cell directory name (as in the container) for act/kappa files: <cell>_<scen>_s0_<cfg>"""
    for f in os.listdir(os.path.join(A, 'act')) if os.path.isdir(os.path.join(A, 'act')) else []:
        if f.startswith(CELL.get(exp_id, '§') + '_') and f.endswith('.json'):
            return f[:-5]
    return None


SC = ['S1', 'M1', 'M2', 'X1']
CF = ['A', 'R', 'P']
NAME = {'A': 'HOCBF-only', 'R': 'v3 reactive', 'P': 'v3 predictive'}
out = []
for s in SC:
    for c in CF:
        i = c + s
        M = j(os.path.join(DOC, 'metrics', f'{i}.json'))
        if M is None:
            out.append(dict(id=i, scen=s, cfg=c, status='missing'))
            continue
        P = j(os.path.join(A, f'{i}_passage.json')) or []
        C = j(os.path.join(A, f'{i}_circ.json'))
        cd = cell_dirname(i)
        ACT = j(os.path.join(A, 'act', f'{cd}.json')) if cd else None
        K = j(os.path.join(A, 'kappa', f'{cd}.json')) if cd else None
        sa, tr, qp, ac = M['safety'], M['tracking'], M['qp'], M['accel']
        cls = [e['cls'] for e in P]
        leads = [e['lead_s'] for e in (ACT or {}).get('encounters', []) if e.get('lead_s') is not None]
        d = dict(id=i, scen=s, cfg=c, status='ok', qp_hz=M['qp_hz'],
                 min_gap=sa['min_gap'], t_below=sa['t_below'], viol_depth=sa['viol_depth'], viol_int=sa['viol_int'],
                 contacts=sa['contacts'], perc_min=sa['perc_min'], sc_min=sa['sc_min'], sigma_min=sa['sigma_min'],
                 reflex=sa['reflex_verdict'],
                 n_enc=len(cls), n_pass=sum(x in ('passage', 'passage_large_deviation') for x in cls),
                 n_pass_clean=cls.count('passage'), n_pass_dev=cls.count('passage_large_deviation'),
                 n_yield=cls.count('yield'), n_blocked=cls.count('blocked'), n_unsafe=cls.count('unsafe'),
                 sides='/'.join(sorted({e.get('side') or '-' for e in P if e['cls'].startswith('passage')})) or '-',
                 off_max=max(((e.get('off_max') or 0) for e in P), default=None),
                 arc_skip_max=max(((e.get('arc_skip') or 0) for e in P), default=None),
                 toward_base_max=max(((e.get('toward_base_max') or 0) for e in P), default=None),
                 cont_rms=tr['cont_rms'], cont_max=tr['cont_max'], track_rms=tr['track_rms'], on_frac=tr['on_frac'],
                 prog=tr['prog_ratio'], coverage=tr['coverage'], on_path_laps=tr['on_path_laps'],
                 rejoin_mean=tr['rejoin_mean'], rejoin_max=tr['rejoin_max'],
                 jerk_p50=ac['jerk_p50'], jerk_p99=ac['jerk_p99'], acc_exec_err=ac['acc_exec_err_rms'],
                 solve_p50=qp['solve_ms_p50'], solve_p99=qp['solve_ms_p99'], rows_mean=qp['rows_mean'],
                 rows_max=qp['rows_max'], fallbacks=qp['fallback_ticks'], fail_frac=qp['numerical_fail_frac'],
                 infeas_frac=qp['math_infeasible_frac'],
                 w_eng=(ACT or {}).get('episode', {}).get('w_gt_005_frac'),
                 eng_far=(ACT or {}).get('episode', {}).get('engaged_with_gap_ge_2he_frac'),
                 lead_med=(sorted(leads)[len(leads) // 2] if leads else None),
                 lead_min=(min(leads) if leads else None))
        if C:
            sm = C['summary']
            pr = [p['eff_ratio'] for p in C.get('paired', []) if p.get('eff_ratio') is not None]
            d.update(vt_med=sm['vt']['median'], s_c_max=sm['s_c']['max'], binding=sm['binding_frac'],
                     slack_obs_max=sm['slack_obs_episode_max'], resid_med=sm['resid']['median'],
                     paired_eff_med=(sorted(pr)[len(pr) // 2] if pr else None), n_paired=len(C.get('paired', [])))
        else:
            T = j(os.path.join(A, f'{i}_tppc.json'))
            if T:
                d.update(slack_obs_max=(T.get('summary') or {}).get('slack_obs_episode_max'))
        if K:
            d.update(kappa_self_med=K['kappa_self']['median'], kappa_act_lt=K.get('kappa_active_rows_min_lt_m0p3'))
        out.append(d)

keys = sorted({k for d in out for k in d}, key=lambda k: list(out[0].keys()).index(k) if k in out[0] else 999)
with open(os.path.join(A, 'final_summary.csv'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    for d in out:
        w.writerow(d)


def f(x, n=3):
    if x is None:
        return '–'
    if isinstance(x, float):
        return f'{x:.{n}f}'
    return str(x)


L = ['# TPPC final campaign: result tables (generated by scripts/final_tables.py)', '']
for s in SC:
    L += [f'## {s}', '',
          '| config | min gap (truth) m | t < d_safe s | max viol mm | contacts | passages (clean / large dev) | blocked | yield | unsafe | side | off max m | arc skip max ° |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for c in CF:
        d = next(x for x in out if x['id'] == c + s)
        if d['status'] != 'ok':
            L.append(f'| {NAME[c]} | missing |||||||||||')
            continue
        L.append(f"| {NAME[c]} | {f(d['min_gap'])} | {f(d['t_below'], 2)} | {f(1000 * d['viol_depth'], 1)} | {d['contacts']} | "
                 f"{d['n_pass']}/{d['n_enc']} ({d['n_pass_clean']} / {d['n_pass_dev']}) | {d['n_blocked']} | {d['n_yield']} | "
                 f"{d['n_unsafe']} | {d['sides']} | {f(d['off_max'], 2)} | {f(d['arc_skip_max'], 0)} |")
    L += ['', '| config | contour RMS m | contour max m | temporal RMS m | within 5 cm | progress | coverage | on-path laps | rejoin mean / max s | jerk p50 / p99 rad/s³ |',
          '|---|---|---|---|---|---|---|---|---|---|']
    for c in CF:
        d = next(x for x in out if x['id'] == c + s)
        if d['status'] != 'ok':
            continue
        L.append(f"| {NAME[c]} | {f(d['cont_rms'])} | {f(d['cont_max'])} | {f(d['track_rms'])} | {f(d['on_frac'], 2)} | "
                 f"{f(d['prog'], 2)} | {f(d['coverage'], 2)} | {f(d['on_path_laps'], 2)} | {f(d['rejoin_mean'], 2)} / "
                 f"{f(d['rejoin_max'], 2)} | {f(d['jerk_p50'], 1)} / {f(d['jerk_p99'], 0)} |")
    L += ['', '| config | engaged frac | engaged with gap ≥ 0.20 m | lead to truth min (median / min) s | v_t median m/s | row binding | s_c max | obstacle slack max | paired effect (median) | κ<−0.3 vs active rows | QP Hz | solve p50 / p99 ms | rows mean / max | fallbacks |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for c in CF:
        d = next(x for x in out if x['id'] == c + s)
        if d['status'] != 'ok':
            continue
        L.append(f"| {NAME[c]} | {f(d.get('w_eng'), 2)} | {f(d.get('eng_far'), 2)} | {f(d.get('lead_med'), 2)} / {f(d.get('lead_min'), 2)} | "
                 f"{f(d.get('vt_med'), 3)} | {f(d.get('binding'), 2)} | {f(d.get('s_c_max'), 3)} | {f(d.get('slack_obs_max'), 3)} | "
                 f"{f(d.get('paired_eff_med'), 2)} | {f(d.get('kappa_act_lt'), 2)} | {f(d['qp_hz'], 1)} | "
                 f"{f(d['solve_p50'], 1)} / {f(d['solve_p99'], 1)} | {f(d['rows_mean'], 1)} / {d['rows_max']} | {d['fallbacks']} |")
    L.append('')
open(os.path.join(A, 'final_tables.md'), 'w').write('\n'.join(L))
print('\n'.join(L))
