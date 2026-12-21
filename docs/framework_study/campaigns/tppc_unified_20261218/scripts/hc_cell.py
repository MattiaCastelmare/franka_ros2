"""TPPC unified campaign (2026-12-18, SIMULATION ONLY): one headless DIAG cell. IN THE CONTAINER.

Copy of the Link Speed Cap ablation's hc_cell.py, unchanged in everything that defines the run (simexp runner, RTF
control 0.3, scene diag, condition full, scorer, episode_start legacy, zone fade off, phase governor off, per-QP-tick
diagnostic CSV, one `ros2 param dump`). Architecture REF_TPPC_NO_LINK_SPEED = REF (E0, D-8-5) with
link_speed_rows_enabled=false in EVERY configuration. Configurations (only the TPPC formulation differs):
  B   HOCBF only: tppc_enabled=false, tppc_study_shadow=true (v0 computed and logged, never applied)
  V1  v0 bias + v1 lexicographic soft row (tppc_qp_row=soft; historical R6 iteration 3, parameters unchanged)
  V2  v1 + v2 rollout policy (tppc_policy=rollout; historical R6 iteration 4, parameters unchanged)
  V3  tppc_formulation=row        (constraint-only circulation, single QP, no bias)
  V4  tppc_formulation=objective  (objective-only circulation, single QP, no bias)
  V5  tppc_formulation=row_task   (v3 row + task-aware predictive tangent)
tppc_study_log (per-QP-tick pickle) in B, V3, V4, V5; not in V1/V2 (the filter refuses it on the lexicographic path).
usage: hc_cell.py <cells_root> <ID> <SCEN> <seed> <CONFIG>
"""
import json, os, subprocess, sys, threading, time, traceback
sys.dont_write_bytecode = True
from ament_index_python.packages import get_package_prefix
sys.path.insert(0, os.path.join(get_package_prefix('franka_simulation_experiments'), 'lib',
                                'franka_simulation_experiments'))
from simexp import batch, procs, runner  # noqa: E402

RTF = float(os.environ.get('ABC_RTF', '0.3'))
WRAP = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'r5_wrap.launch.py')
RTF_LOG = []
_orig_start = procs.Launch.start
_orig_init = procs.Launch.__init__


def _init(self, args, log_path, env=None, partition=None):
    if os.environ.get('R5_FILTER_PARAMS') and args[:2] == ['franka_simulation_experiments', 'gz_cbf_stack.launch.py']:
        args = [WRAP] + list(args[2:])
    _orig_init(self, args, log_path, env, partition)


def _start_and_set_rtf(self):
    r = _orig_start(self)

    def setter():
        env = dict(os.environ, IGN_PARTITION=self.partition)
        t_end = time.time() + 180.0
        while time.time() < t_end and self.alive():
            p = subprocess.run(
                ['ign', 'service', '-s', '/world/fr3_cbf_lab_diag/set_physics', '--reqtype',
                 'ignition.msgs.Physics', '--reptype', 'ignition.msgs.Boolean', '--timeout', '2000',
                 '--req', f'max_step_size: 0.001, real_time_factor: {RTF}'],
                env=env, capture_output=True, text=True)
            if 'data: true' in p.stdout:
                RTF_LOG.append({'rtf_target': RTF, 'set_after_wall_s': time.time() - t0})
                return
            time.sleep(0.5)
        RTF_LOG.append({'rtf_target': RTF, 'set': False})
    t0 = time.time()
    threading.Thread(target=setter, daemon=True).start()
    return r


procs.Launch.__init__ = _init
procs.Launch.start = _start_and_set_rtf

# S1 static on the path; M1 crossing the path (lateral, in the path plane); M2 approaching the forearm/wrist and
# the path along a diagonal; M3 touring the task circle itself (sustained interaction, 40 s).
SCEN = {'S1': ('pentagon_on_path', 30.0), 'M1': ('pentagon_lateral_osc', 30.0),
        'M2': ('pentagon_sweep', 30.0), 'M3': ('pentagon_wander_close', 40.0)}
LEGACY_OFF = {'lateral_evasion': 'false', 'livelock_escape': 'false', 'outrun_evasion': 'false',
              'enable_go_around': 'false'}
REF_S5 = ['cbf_tangential_gain=0.0', 'tppc_enabled=true', 'publish_task_preview=true']
REF_EXTRA = {'state_governor': 'false'}
REF_FP = 'hocbf_geometric_term=measured;retreat_cap_enabled=false'


NOCAP = ';link_speed_rows_enabled=false'
FORM = {'B': '', 'V1': ';tppc_qp_row=soft', 'V2': ';tppc_qp_row=soft;tppc_policy=rollout',
        'V3': ';tppc_formulation=row', 'V4': ';tppc_formulation=objective', 'V5': ';tppc_formulation=row_task'}
STUDY_LOG = {'B', 'V3', 'V4', 'V5'}


def config_params(cfg):
    """(filter-param string without the log paths, stage5 list, description)."""
    if cfg == 'B':
        s5 = [x if x != 'tppc_enabled=true' else 'tppc_enabled=false' for x in REF_S5]
        return (REF_FP + NOCAP + ';tppc_study_shadow=true', s5,
                dict(link_speed_cap='off', tppc='off; shadow v0 computed and logged, never applied'))
    return REF_FP + NOCAP + FORM[cfg], list(REF_S5), dict(link_speed_cap='off', tppc=cfg)


CHECK = ['retreat_cap_enabled', 'link_speed_rows_enabled', 'state_governor_enabled', 'tppc_enabled', 'tppc_qp_row',
         'tppc_policy', 'hocbf_geometric_term', 'hocbf_obstacle_accel', 'self_collision_pieces', 'd_safe',
         'cbf_tangential_gain', 'enable_go_around', 'enable_lateral_evasion', 'enable_livelock_escape',
         'enable_outrun_evasion', 'zone_task_fade_enabled', 'enable_obstacle_memory', 'joint_limit_rows_enabled',
         'singularity_rows_enabled', 'slew_box_enabled', 'slew_yields_to_state_box', 'accel_box_clip_to_limits',
         'brake_slew_limited', 'qp_failure_policy', 'accept_inaccurate_qp', 'obstacle_slack_max', 'cbf_slack_mode',
         'velocity_box_mode', 'velocity_box_margin', 'position_brake_eta', 'position_margin_rad', 'max_qddot_delta',
         'qp_rate_hz', 'hard_campaign_enabled', 'hard_campaign_hard_families', 'hard_campaign_box_terms',
         'hard_campaign_diag_csv', 'minimal_campaign_qp_slew', 'minimal_campaign_firmware_envelope', 'rho_slack', 'rho_slack_self_collision', 'rho_slack_joint_limit',
         'rho_slack_singularity', 'rho_slack_link_speed', 'tppc_study_shadow', 'tppc_study_log', 'publish_task_preview',
         'tppc_gain', 'tppc_speed', 'tppc_engage_margin', 'tppc_cut_margin', 'tppc_commit_margin', 'tppc_max_bias',
         'tppc_max_jerk', 'tppc_max_accel', 'tppc_damping', 'tppc_turn_tau', 'tppc_obstacle_radius',
         'tppc_preview_max_age_s', 'self_collision_rows_enabled', 'executor_mode', 'compute_opts',
         'link_speed_max', 'link_speed_reaction_s', 'link_speed_v_at_d_safe', 'link_speed_horizon_s',
         'link_speed_activate_frac', 'k0_cbf', 'k1_cbf', 'qddot_accel_limits', 'iso_enabled',
         'tppc_formulation', 'tppc_circ_rho', 'tppc_row_rho', 'tppc_row_slack_tol', 'tppc_v2_period_s',
         'tppc_v2_horizon_s', 'tppc_v2_steps', 'tppc_v2_hysteresis', 'tppc_v2_dwell_s']

if __name__ == '__main__':
    root, cid, sk, seed, cfg = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5]
    scen, dur = SCEN[sk]
    rd = os.path.join(root, f'{cid}_{sk}_s{seed}_{cfg}')
    os.makedirs(rd)
    fp, s5c, desc = config_params(cfg)
    fp += ';hard_campaign_diag_csv=' + os.path.join(rd, 'campaign_diag.csv')
    if cfg in STUDY_LOG:
        fp += ';tppc_study_log=' + os.path.join(rd, 'tppc_study.pkl')
    os.environ['R5_FILTER_PARAMS'] = fp
    s5 = ['cbf_timing_diag=true', 'compute_opts=all'] + s5c
    extra = {'phase_governor': 'false', 'governor_feedforward': 'original', 'zone_task_fade_enabled': 'false',
             'state_governor_diag': 'false', 'stage5_set': ';'.join(s5), 'episode_start': 'legacy'}
    extra.update(REF_EXTRA)
    LIVE = {}

    def probe():
        env = dict(os.environ, ROS_DOMAIN_ID='77')
        t_end = time.time() + 600
        while time.time() < t_end:
            if os.path.exists(os.path.join(rd, 'launch.log')) and 'SIM episode START at' in open(
                    os.path.join(rd, 'launch.log'), errors='replace').read():
                break
            time.sleep(2)
        try:
            filt = []
            for _ in range(10):                           # the filter may appear after the episode start line
                nodes = subprocess.run(['ros2', 'node', 'list'], env=env, capture_output=True, text=True,
                                       timeout=30).stdout.split()
                filt = [n for n in nodes if n.endswith('cbf_safety_filter')]
                if filt:
                    break
                time.sleep(2)
            LIVE['nodes'] = {'filter': filt}
            if filt:
                import yaml
                p = subprocess.run(['ros2', 'param', 'dump', filt[0]], env=env, capture_output=True, text=True,
                                   timeout=60)
                try:
                    d = yaml.safe_load(p.stdout)
                    prm = next(iter(d.values()))['ros__parameters']
                    with open(os.path.join(rd, 'live_param_dump.yaml'), 'w') as fh:
                        fh.write(p.stdout)
                    for k in CHECK:
                        LIVE[k] = repr(prm.get(k, '<absent>'))
                    LIVE['_source'] = 'ros2 param dump'
                    return
                except Exception as e:                    # noqa: BLE001
                    LIVE['dump_error'] = repr(e)[:200] + ' ' + p.stdout[:200] + p.stderr[:200]
            for k in CHECK:
                if filt:
                    p = subprocess.run(['ros2', 'param', 'get', filt[0], k], env=env, capture_output=True,
                                       text=True, timeout=30)
                    LIVE[k] = (p.stdout.strip() or p.stderr.strip())[:160]
        except Exception as e:                            # noqa: BLE001
            LIVE['error'] = repr(e)

    threading.Thread(target=probe, daemon=True).start()
    c = dict(scenario=scen, condition='full', seed=seed, perception='true')
    rr = runner.run_cell(rd, condition='full', scenario=scen, seed=seed, duration_s=dur, perception='true',
                         scene='diag', sets=LEGACY_OFF, timeout_s=900.0, extra_args=extra)
    out = dict(cell=c, scenario_key=sk, config=cfg, config_desc=desc, extra_args=extra, sets=LEGACY_OFF,
               filter_params=fp, perception='true', duration_s=dur, scene='diag', SIM=True, wall_s=rr['wall_s'],
               timed_out=rr['timed_out'], leftovers=rr['leftovers'], returncode=rr['returncode'],
               rtf_control=RTF_LOG, live_params=LIVE)
    try:
        out.update(batch.score_cell(rd, c))
        out['ok'] = batch.cell_ok(out)
    except Exception:                                     # noqa: BLE001
        out['ok'] = False
        out['error'] = traceback.format_exc()
    with open(os.path.join(rd, 'cell_result.json'), 'w') as f:
        json.dump(out, f, indent=1, default=batch._json_default)
    print(json.dumps({k: out.get(k) for k in ('scenario_key', 'config', 'ok', 'timed_out', 'returncode', 'wall_s')}))
