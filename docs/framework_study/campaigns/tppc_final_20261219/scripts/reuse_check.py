"""Plan §4: the reused unified cells must have exactly the configuration hc_cell.py builds for A / P. IN THE CONTAINER."""
import json
src = open('/home/user/tppc_final_20261219/scripts/hc_cell.py').read().split("if __name__ == ")[0]
ns = {'__file__': '/home/user/tppc_final_20261219/scripts/hc_cell.py'}
exec(compile(src, 'hc_cell', 'exec'), ns)
out = {}
for cfg, cell in [('A', 'B01_S1_s0_B'), ('A', 'B02_M1_s0_B'), ('P', 'V301_S1_s0_V3'), ('P', 'V302r1_M1_s0_V3')]:
    c = json.load(open(f'/home/user/tppc_final_20261219/cells/{cell}/cell_result.json'))
    fp, s5, desc = ns['config_params'](cfg)
    old = ';'.join(x for x in c['filter_params'].split(';')
                   if not x.startswith(('hard_campaign_diag_csv', 'tppc_study_log')))
    old_s5 = [x for x in c['extra_args']['stage5_set'].split(';') if x not in ('cbf_timing_diag=true', 'compute_opts=all')]
    new_extra = {'phase_governor': 'false', 'governor_feedforward': 'original', 'zone_task_fade_enabled': 'false',
                 'state_governor_diag': 'false', 'episode_start': 'legacy', 'state_governor': 'false'}
    ex = {k: v for k, v in c['extra_args'].items() if k != 'stage5_set'}
    lp = c.get('live_params') or {}
    out[cell] = dict(config=cfg, filter_params_equal=(old == fp), old=old, new=fp, stage5_equal=(old_s5 == s5),
                     extra_equal=(ex == new_extra), sets_equal=(c['sets'] == ns['LEGACY_OFF']),
                     scenario=c['cell']['scenario'], seed=c['cell']['seed'], duration=c['duration_s'], scene=c['scene'],
                     rtf=c['rtf_control'], study_log=('tppc_study_log' in c['filter_params']),
                     live={k: lp.get(k) for k in ('tppc_formulation', 'link_speed_rows_enabled', 'tppc_enabled',
                                                  'tppc_study_shadow', 'd_safe', 'tppc_circ_rho', 'tppc_activation')})
print(json.dumps(out, indent=1))
