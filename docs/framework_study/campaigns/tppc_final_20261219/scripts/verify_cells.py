#!/usr/bin/env python3
"""TPPC final campaign (copy of the unified campaign's, + configs A/R/P and tppc_activation): per-cell runtime verification of REF_TPPC_NO_LINK_SPEED and of the formulation (plan §2).
IN THE CONTAINER. For each cell: live parameters (ros2 param dump, cell_result.json), the per-tick diagnostic CSV
(no Link Speed Cap rows, its slack zero, families present), and for cells with a study log: no G_SPD rows, s_spd ≡ 0,
the QP target = the nominal (B, V3-V5: no bias applied), w and t̂ present.
usage: verify_cells.py <cell_dir> ...   -> JSON on stdout
"""
import csv, json, pickle, sys
import numpy as np
from franka_experiments.utils import cbf_state_rows as csr

NV = 7
EXPECT = {'link_speed_rows_enabled': 'False', 'retreat_cap_enabled': 'False', 'state_governor_enabled': 'False',
          'hocbf_geometric_term': "'measured'", 'hocbf_obstacle_accel': "'off'", 'enable_go_around': 'False',
          'enable_lateral_evasion': 'False', 'enable_livelock_escape': 'False', 'enable_outrun_evasion': 'False',
          'zone_task_fade_enabled': 'False', 'slew_box_enabled': 'True', 'slew_yields_to_state_box': 'True',
          'joint_limit_rows_enabled': 'True', 'singularity_rows_enabled': 'True', 'self_collision_rows_enabled': 'True',
          'd_safe': '0.1', 'cbf_tangential_gain': '0.0'}
FORM = {'B': ("'bias'", 'False', "'off'", "'geometric'"), 'A': ("'bias'", 'False', "'off'", "'geometric'"),
        'V3': ("'row'", 'True', "'off'", "'geometric'"), 'P': ("'row'", 'True', "'off'", "'geometric'"),
        'R': ("'row'", 'True', "'off'", "'geometric'")}
ACT = {'A': 'predictive', 'B': 'predictive', 'V3': 'predictive', 'P': 'predictive', 'R': 'reactive'}
out = {}
for cell in sys.argv[1:]:
    cr = json.load(open(cell + '/cell_result.json'))
    cfg = cr['config']
    lp = cr.get('live_params') or {}
    norm = lambda v: str(v).replace('Boolean value is: ', '').replace('String value is: ', '').strip()
    bad = {k: lp.get(k) for k, v in EXPECT.items() if norm(lp.get(k)) != v}
    f, te, qr, pol = FORM[cfg]
    if cfg == 'L' and 'tppc_formulation' not in lp:     # reused V0 cells ran before the key existed: only 'bias' existed
        lp = dict(lp, tppc_formulation="'bias'", tppc_formulation_note='key absent (pre-v3 build), implied bias')
    act = norm(lp.get('tppc_activation', "'predictive'")).strip("'")
    if 'tppc_activation' not in lp:                     # reused unified cells: the key did not exist = predictive
        act = 'predictive'
    form_ok = (norm(lp.get('tppc_formulation')) == f and norm(lp.get('tppc_enabled')) == te
               and norm(lp.get('tppc_qp_row')) == qr and norm(lp.get('tppc_policy')) == pol and act == ACT[cfg])
    R = list(csv.DictReader(open(cell + '/campaign_diag.csv')))
    col = lambda k: np.array([float(r[k]) for r in R])
    d = dict(config=cfg, live_params_unexpected=bad, formulation_flags_ok=bool(form_ok),
             live_formulation=[norm(lp.get(k)) for k in ('tppc_formulation', 'tppc_enabled', 'tppc_qp_row', 'tppc_policy')]
             + [act],
             ticks=len(R), n_spd_max=float(col('n_spd').max()), slack_spd_max_abs=float(np.abs(col('slack_spd')).max()),
             fam_present_frac={k: round(float((col('n_' + k) > 0).mean()), 3) for k in ('obs', 'sc', 'qlim', 'sing', 'spd')},
             levels=sorted(set(r['level'] for r in R)), qp_rate_hz=cr['closed_loop'].get('qp_rate_hz'))
    try:
        rows = []
        with open(cell + '/tppc_study.pkl', 'rb') as fh:
            while True:
                try:
                    r = pickle.load(fh)
                except (EOFError, pickle.UnpicklingError):
                    break
                if r.get('kind') != 'header':
                    rows.append(r)
        spd_rows = sum(int(np.sum(np.asarray(r['group']) == csr.G_SPD)) for r in rows if r.get('n_c'))
        xs = [abs(float(r['x'][NV + csr.G_SPD])) for r in rows if r.get('x') is not None]
        iso = max(float(np.max(np.abs(-r['qvec'][:NV] - r['pre']))) for r in rows)
        d.update(pkl_ticks=len(rows), g_spd_rows=spd_rows, x_s_spd_max=max(xs) if xs else None,
                 qp_target_minus_nominal_max_abs=iso,
                 circ_active_ticks=sum(1 for r in rows if r.get('circ')),
                 bias_logged_max=max((float(np.linalg.norm(r['bias'])) for r in rows if r.get('bias') is not None),
                                     default=None))
    except FileNotFoundError:
        d.update(pkl_ticks=None)
    out[cell.rstrip('/').split('/')[-1]] = d
print(json.dumps(out, indent=1, default=float))
