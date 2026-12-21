#!/usr/bin/env python3
"""Hard-constraint ablation campaign (2026-12-16, SIMULATION ONLY): one headless DIAG cell. Runs IN THE CONTAINER.

Copy of the R10 runner r5_cell.py (evidence dir r10_hocbf_terms_20261215/scripts), unchanged in everything that
defines the run (simexp runner, RTF control 0.3, scene diag, condition full, scorer, live-parameter probe,
episode_start legacy, zone fade off, phase governor off). Differences:
  * configurations instead of arms: A0 = the REF arm verbatim (D-8-4); H<digits> = REF + the campaign flags
    (hard_campaign_*), digits = removed families 1 Link Speed Cap, 2 Acceleration Bounds, 3 Velocity Envelope,
    4 Position Braking Bounds, 5 Slew Rate (H0 = nothing removed);
  * every cell writes the per-QP-tick campaign diagnostic CSV (hard_campaign_diag_csv, diagnostics only);
  * duration = the scenario's own T (30 s; 40 s for pentagon_wander_close);
  * scenario keys S1/M1/M2/M3.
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
FAMILY_DIGIT = {'1': 'spd', '2': 'accel', '3': 'velocity', '4': 'position', '5': 'slew'}
HARD_ALL = ['obs', 'sc', 'qlim', 'sing', 'spd']
BOX_ALL = ['accel', 'velocity', 'position', 'slew']


def config_params(cfg):
    """(filter-param string without the diag path, description dict). A0 = REF verbatim."""
    if cfg == 'A0':
        return REF_FP, dict(hard=False, removed=[], hard_families=[], box_terms=BOX_ALL, link_speed=True)
    assert cfg[0] == 'H' and (cfg == 'H0' or set(cfg[1:]) <= set(FAMILY_DIGIT)), cfg
    removed = [] if cfg == 'H0' else [FAMILY_DIGIT[d] for d in sorted(cfg[1:])]
    link_speed = 'spd' not in removed
    hard = [f for f in HARD_ALL if link_speed or f != 'spd']
    box = [b for b in BOX_ALL if b not in removed]
    fp = (REF_FP + ';hard_campaign_enabled=true;hard_campaign_hard_families=' + ','.join(hard)
          + ';hard_campaign_box_terms=' + (','.join(box) if box else 'none'))
    if not link_speed:
        fp += ';link_speed_rows_enabled=false'
    return fp, dict(hard=True, removed=removed, hard_families=hard, box_terms=box, link_speed=link_speed)


CHECK = ['retreat_cap_enabled', 'link_speed_rows_enabled', 'state_governor_enabled', 'tppc_enabled', 'tppc_qp_row',
         'tppc_policy', 'hocbf_geometric_term', 'hocbf_obstacle_accel', 'self_collision_pieces', 'd_safe',
         'cbf_tangential_gain', 'enable_go_around', 'enable_lateral_evasion', 'enable_livelock_escape',
         'enable_outrun_evasion', 'zone_task_fade_enabled', 'enable_obstacle_memory', 'joint_limit_rows_enabled',
         'singularity_rows_enabled', 'slew_box_enabled', 'slew_yields_to_state_box', 'accel_box_clip_to_limits',
         'brake_slew_limited', 'qp_failure_policy', 'accept_inaccurate_qp', 'obstacle_slack_max', 'cbf_slack_mode',
         'velocity_box_mode', 'velocity_box_margin', 'position_brake_eta', 'position_margin_rad', 'max_qddot_delta',
         'qp_rate_hz', 'hard_campaign_enabled', 'hard_campaign_hard_families', 'hard_campaign_box_terms',
         'hard_campaign_diag_csv', 'rho_slack', 'rho_slack_self_collision', 'rho_slack_joint_limit',
         'rho_slack_singularity', 'rho_slack_link_speed']

if __name__ == '__main__':
    root, cid, sk, seed, cfg = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), sys.argv[5]
    scen, dur = SCEN[sk]
    rd = os.path.join(root, f'{cid}_{sk}_s{seed}_{cfg}')
    os.makedirs(rd)
    fp, desc = config_params(cfg)
    fp += ';hard_campaign_diag_csv=' + os.path.join(rd, 'campaign_diag.csv')
    os.environ['R5_FILTER_PARAMS'] = fp
    s5 = ['cbf_timing_diag=true', 'compute_opts=all'] + REF_S5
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
            nodes = subprocess.run(['ros2', 'node', 'list'], env=env, capture_output=True, text=True,
                                   timeout=30).stdout.split()
            filt = [n for n in nodes if n.endswith('cbf_safety_filter')]
            LIVE['nodes'] = {'filter': filt}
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
