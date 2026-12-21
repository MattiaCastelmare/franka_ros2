"""SIM. Pipeline A, closed loop, against the Gazebo FR3: one experiment, one command.

    ros2 launch franka_simulation_experiments gz_cbf_stack.launch.py \\
        condition:=kf [motion:=pentagon|scenario|rl] [scenario:=<name>] [seed:=0] \\
        [perception:=true|false|emulated] [scene:=rig|bare|diag|diag_bare] \\
        [gui:=false] [duration_s:=0]

What runs (docs/gz_cbf_experiments_plan.md §5):

  franka_simulation/gz_fr3_plant.launch.py   Gazebo + FR3 + RSP + 30 Hz republisher + JSB
  franka_experiments/torque_control_stack    INCLUDED, unchanged, with external_plant:=true:
      real_time_distance, cbf_safety_filter, qddot_to_torque, the commander,
      experiment_logger, and the rt_torque_controller spawner
  sim-only nodes                              reflex_monitor, episode_supervisor, a sim bag

Every node runs on sim time (``SetParameter(use_sim_time)``, plan H6). Every
toggle of the condition is passed explicitly (plan H12, ground rule 3), and the
run directory gets a run_manifest_sim.json saying so. Outputs go under
``franka_simulation_experiments/sim_runs/``, never next to hardware logs.
"""
import json
import os
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter

_ARGS = {
    'condition': ('', 'residual | kf | imm | imm+pred (REQUIRED, config/conditions.yaml)'),
    'set': ('', 'Per-run overrides, "key=value;key=value" (cbf flags, imm_enabled, prediction)'),
    'motion': ('', 'pentagon | scenario | rl: who publishes /NS_1/qddot_nom. Empty = the '
                   "scenario's (catalog/throws/tests: scenario commander; pentagon_*: pentagon), "
                   'pentagon without a scenario'),
    'scenario': ('', 'Scenario name in config/scenarios.yaml'),
    'seed': ('0', 'Episode seed (start-phase offset, optional jitter, adapter noise)'),
    'perception': ('true', 'true: simulated D455 + depth_sim_adapter + real_time_distance; '
                           "emulated: cbf_scenarios' perception emulation from truth "
                           '(emulated_perception, needs a scenario); false: none'),
    'emulated_fps': ('90', '[Hz] perception:=emulated frame rate (the full chain measures 90)'),
    'scene': ('', 'rig | bare | diag | diag_bare (simexp.sim_config.SCENES: which lab '
                  'the world, the camera pose and the depth intrinsics come from). '
                  "Empty = the scenario's, else rig"),
    'gui': ('false', 'Ignition GUI client (headless otherwise)'),
    'duration_s': ('', "[s sim] stop the run after this long. Empty = the scenario's T "
                       '(0 = run until stopped)'),
    'run_dir': ('', 'Run directory. Empty = a new one under sim_runs/'),
    'record_bag': ('true', 'ros2 bag record --use-sim-time of the non-image topics'),
    'filter_cpu': ('', 'Pin cbf_safety_filter (all threads) to this CPU, e.g. an isolated core. '
                       'Empty = unpinned (the Phase 5 batch). On a shared host the QP loop '
                       'loses ticks: 245 Hz unpinned vs 300 Hz pinned, measured. Avoid CPU 3 '
                       'while the real robot runs on this host (its rt_pin_cpu core)'),
    'rl_onnx_model': ('', 'motion:=rl only'),
    # H2 (harness, opt-in): WHEN the obstacle is born. legacy = the supervisor's original start,
    # unchanged; phase = after one clean tracked cycle, at the curve phase start_phase
    # (episode_supervisor.py, simexp/phase_start.py). motion:=pentagon only.
    'episode_start': ('legacy', 'legacy | phase (H2 phase-aligned obstacle birth)'),
    'start_phase': ('0.0', '[cycles] episode_start:=phase only: curve phase of the birth'),
    'start_timeout_s': ('90.0', '[s sim] episode_start:=phase only: fail the run (no birth) after'),
    # 2026-12-01 (F-8-127): the qualifier's tracking tolerance. Default = the supervisor's own 0.02 m
    # (unchanged). In the furnished DIAG scene the filter's reaction to furniture lifts the tracking error
    # to 3-4 cm once per 6 s cycle, so a clean 2 cm cycle never occurs and the episode never starts.
    'start_track_err_max': ('0.02', '[m] episode_start:=phase only: qualifier tracking tolerance'),
    # EXPERIMENT (experiment/cbf-reactivity, reversible): pentagon_qddot_commander's obstacle-
    # driven phase governor (governor_enabled). false = the node's own default (off since
    # 2026-11-24, A/B/C campaign governor_abc_20261123); true = enable it (configs A / B).
    'phase_governor': ('false', 'pentagon_qddot_commander governor_enabled: false = phase '
                                'governor off (sigma = 1 always, default); true = governor on'),
    # EXPERIMENT (experiment/cbf-reactivity, reversible): the zone ladder's task fade (SHP-1) in
    # cbf_safety_filter (zone_task_fade_enabled). false = OFF, the default since 2026-11-24 (A/B
    # study zone_fade_ab_20261124, decision D-8-2) and fr3_control.yaml's own default; true =
    # the pre-2026-11-24 behaviour. Only the nominal fade: row gains / slack multipliers unchanged.
    'zone_task_fade_enabled': ('false', 'cbf_safety_filter zone_task_fade_enabled: false = zone-'
                                        'ladder nominal fade off (default); true = fade on'),
    # The SHP-1 campaign's name for the same switch. Refused (not silently ignored) so an old
    # command line cannot run with a different fade setting than it asks for.
    'zone_task_fade': ('', 'RENAMED to zone_task_fade_enabled; any value is an error'),
    # EXPERIMENT (experiment/cbf-reactivity, SHP-2 study, reversible): cbf_safety_filter's STATE
    # governor. Empty = fr3_control.yaml (state_governor_enabled: true, all three terms on); no
    # SetParameter is emitted, so the run is the shipped configuration. A condition that sets one of
    # these keys itself is refused (its node-specific value would silently win over the global one).
    'state_governor': ('', 'cbf_safety_filter state_governor_enabled: empty = yaml (true); '
                           'true | false'),
    'state_governor_terms': ('', 'SHP-2 per-term ablation: empty = yaml (vel,sing,sc all on); else '
                                 'the comma list of terms kept ON (subset of vel,sing,sc) or none'),
    'state_governor_fix': ('', 'SHP-2 config C (experimental): true = state_governor_mode_fix '
                               '(D1, D2) and governor_qdot_deadband 0.02 (F-3-15); empty = yaml'),
    'state_governor_diag': ('false', 'cbf_safety_filter state_governor_diag: true = publish '
                                     '/NS_1/state_governor_diag (shadow governor when it is off)'),
    'governor_feedforward': ('original', 'pentagon_qddot_commander governor_feedforward: original '
                                         '= shipped (F-3-3); consistent = chain rule on sigma'),
    # R7 (experiment/obstacle-aware-reference, 2026-12-14, opt-in): which phase law drives the pentagon.
    'pentagon_reference': ('time', 'motion:=pentagon only: time = shipped; obstacle_aware = the '
                                   'reference waits for an obstacle and skips a blocked arc (R7); '
                                   'deformed = the path goes around the obstacle (R9)'),
    # EXPERIMENT (experiment/cbf-reactivity, Stage 5, reversible): the P1-P4 switches, as
    # "key=value;key=value". Only the keys in _STAGE5_KEYS are accepted (a misspelt key is an error,
    # never a silently dead override). Empty = nothing emitted, the yaml values stand.
    'stage5_set': ('', 'Stage 5 switches "key=value;..." (P1 stamped nominal, P2 slack / '
                       'normalisation, P3 slew priority, P4 velocity horizon); empty = yaml'),
    # EXPERIMENT (experiment/cbf-reactivity, Stage 5 extension, SIMULATION-ONLY, reversible):
    # qddot_to_torque's feedforward gets the plant's own rotor disks (F-8-100). false = nothing
    # emitted, ff_armature stays all zeros (the model the real robot uses).
    'ff_armature_comp': ('false', 'SIM-ONLY: true = qddot_to_torque ff_armature = the Gazebo '
                                  "plant's gz_robot_description.ARMATURE; false = shipped"),
}

_ONE_THREAD = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}

#: What smoothness_report.py, latency_budget.py bag and the scoring read; no images.
BAG_TOPICS = ['/NS_1/franka/joint_states', '/NS_1/joint_states', '/NS_1/qddot_nom',
              '/NS_1/qddot_safe', '/NS_1/torque_cmd', '/NS_1/cbf_status', '/NS_1/ee_actual',
              '/NS_1/ee_desired', '/cbf/per_link_distances', '/tf', '/tf_static', '/clock',
              '/sim/truth/obstacles', '/sim/truth/cp_gaps', '/sim/truth/obstacle_poses',
              '/sim/truth/obstacle_poses_vel', '/sim/reflex', '/sim/episode',
              '/sim/episode_start',
              # SHP-2 diagnostics; published only with state_governor_diag:=true
              '/NS_1/state_governor_diag',
              # Stage 5 P1; published only with stage5_set:=publish_stamped_nominal=true / nominal_source=stamped
              '/NS_1/qddot_nom_stamped', '/NS_1/cbf_nominal_diag',
              # Stage 5 extension; published only with stage5_set:=cbf_timing_diag=true
              '/NS_1/cbf_timing_diag',
              # R4; published only with stage5_set:=wei_circulation=hard|soft
              '/NS_1/cbf_circulation_diag',
              # R7, R9; published only with pentagon_reference:=obstacle_aware|deformed
              '/NS_1/reference_state']


def _simexp():
    lib = os.path.join(get_package_prefix('franka_simulation_experiments'), 'lib',
                       'franka_simulation_experiments')
    if lib not in sys.path:
        sys.path.insert(0, lib)
    from simexp import conditions, sim_config
    return conditions, sim_config


def _resolve_scenario(name: str, seed: int, sc, paths: dict):
    """(resolved scenario, d_safe): catalog entry, seeded, outside the barrier at start."""
    import yaml
    from simexp import scenario_catalog
    from simexp.truth_geometry import TruthGeometry, load_perception_config
    _, grd = sc.franka_simulation_utils()
    with open(paths['fr3_control']) as f:
        d_safe = float(yaml.safe_load(f)['params']['d_safe'])
    r = scenario_catalog.resolve(name, seed=seed)
    _, rsp = grd.build_descriptions(grd.process_xacro('fr3', hand=True), initial_q=r['q0'])
    cps = TruthGeometry(rsp, load_perception_config(paths['fr3_complete'])).control_points(r['q0'])
    r = scenario_catalog.enforce_start_clearance(r, cps, d_safe)
    return r, d_safe


def _parse_set(s: str) -> dict:
    import yaml
    out = {}
    for kv in [x for x in s.replace(',', ';').split(';') if x.strip()]:
        k, v = kv.split('=', 1)
        out[k.strip()] = yaml.safe_load(v)
    return out


_GOV_TERMS = ('vel', 'sing', 'sc')

#: stage5_set:= accepts exactly these parameters (cbf_safety_filter, except publish_stamped_nominal:
#: pentagon_qddot_commander). Each is declared by its node and defaults to the shipped behaviour.
_STAGE5_KEYS = (
    # P1
    'publish_stamped_nominal', 'nominal_source', 'nom_max_age_s', 'nom_future_tol_s',
    'nominal_period_s', 'nominal_qos_reliability', 'nominal_pub_qos_depth',
    # P2
    'cbf_row_normalize', 'cbf_row_norm_floor', 'cbf_slack_mode', 'cbf_row_slack_l1',
    'cbf_lex_delta',
    # P3
    'slew_priority', 'slew_soft_rho', 'torque_rate_rows', 'torque_rate_max', 'torque_rate_fraction',
    # P4
    'velocity_box_mode', 'velocity_box_horizon_s', 'velocity_box_latency_s',
    # Stage 5 extension: self-collision ċ (F-8-96), self-collision state timing, diagnostics
    'self_collision_cdot', 'sc_rows_refresh', 'sc_state_delay_s', 'sc_predict_s',
    'cbf_timing_diag', 'nominal_stamped_check_s',
    # Stage 5 extension (2026-11-27): endpoint-piece self-collision rows
    'self_collision_pieces',
    # 2026-12-01: opt-in computational optimisations (utils/compute_opts.py)
    'compute_opts',
    # R4 (2026-12-01): Wei et al. circulation inequality (utils/wei_circulation.py), and the tangential
    # bias gain, so that the comparison arms can switch the legacy mechanism off in condition full
    'wei_circulation', 'wei_circ_length_scale', 'wei_circ_eta', 'wei_circ_d1', 'wei_circ_d2',
    'wei_circ_d3', 'wei_circ_d4', 'wei_circ_d5', 'wei_circ_rho', 'wei_circ_slack_tol',
    'wei_circ_min_norm', 'cbf_tangential_gain',
    # R6 (2026-12-02): TPPC v0 (utils/tppc.py; filter) and the commander's task preview
    'tppc_enabled', 'tppc_obstacle_radius', 'tppc_engage_margin', 'tppc_cut_margin',
    'tppc_commit_margin', 'tppc_gain', 'tppc_speed', 'tppc_max_accel', 'tppc_max_bias',
    'tppc_max_jerk', 'tppc_damping', 'tppc_turn_tau', 'tppc_preview_max_age_s',
    'publish_task_preview', 'task_preview_horizon_s', 'task_preview_points',
    # R6 v1 (2026-12-02): soft circulation row (filter)
    'tppc_qp_row', 'tppc_row_rho', 'tppc_row_slack_tol',
    # R6 v2 (2026-12-02): rollout policy selection (filter)
    'tppc_policy', 'tppc_v2_period_s', 'tppc_v2_horizon_s', 'tppc_v2_steps', 'tppc_v2_hysteresis',
    'tppc_v2_dwell_s',
    # R7 (2026-12-14): obstacle_aware_commander's phase law (utils/reference_phase.RefPhaseConfig)
    'ref_block_margin', 'ref_clear_margin', 'ref_near_margin', 'ref_lookahead_s', 'ref_stop_buffer',
    'ref_brake_s', 'ref_static_s', 'ref_static_speed', 'ref_static_disp', 'ref_min_frames',
    'ref_wait_max_s', 'ref_rejoin_tol', 'ref_rejoin_max_s', 'ref_skip_max_s', 'ref_skip_free_arc',
    'ref_memory_s', 'ref_stale_s', 'ref_obstacle_radius', 'ref_min_obstacle_z',
    # R9 (2026-12-14): path_deform_commander (utils/path_deform.DeformConfig)
    'def_margin', 'def_still_detour', 'def_mixed_range', 'def_elastic_iters', 'def_elastic_in', 'def_elastic_out',
    'def_plane_weight', 'def_max_detour', 'def_smooth', 'def_field_omega', 'def_field_speed',
    'def_release_speed', 'def_plan_period_s', 'def_dwell_s', 'def_switch_gain', 'def_switch_gain_open', 'def_motion_memory_s',
    'def_choice_horizon_s', 'def_margin_behind', 'def_behind_weight', 'def_behind_weight_moving',
    'def_inward_weight', 'def_forearm_gap', 'def_forearm_block', 'def_err_lo', 'def_err_hi',
    'def_accel_max', 'def_speed_max', 'def_fit_tol', 'def_wait_max_s', 'def_creep', 'def_brake_s', 'def_predict_s', 'def_static_speed',
    'def_moved_m', 'def_min_frames', 'def_memory_s', 'def_still_memory_s', 'def_stale_s', 'def_obstacle_radius',
    'def_min_obstacle_z', 'def_camera_x', 'def_camera_y', 'def_camera_z',
)


def _stage5_params(p: dict) -> dict:
    """stage5_set:= as {parameter: value}; {} when empty (the yaml values stand)."""
    out = _parse_set(p['stage5_set']) if p['stage5_set'].strip() else {}
    bad = sorted(k for k in out if k not in _STAGE5_KEYS)
    if bad:
        raise RuntimeError(f'stage5_set: unknown key(s) {bad}; accepted: {", ".join(_STAGE5_KEYS)}')
    if out.get('nominal_source') == 'stamped' and out.get('publish_stamped_nominal') is not True:
        raise RuntimeError('stage5_set: nominal_source=stamped needs publish_stamped_nominal=true '
                           '(otherwise nothing publishes the stamped topic and the filter brakes)')
    if out.get('tppc_policy', 'geometric') != 'geometric' and out.get('tppc_qp_row') != 'soft':
        raise RuntimeError('stage5_set: tppc_policy=rollout needs tppc_qp_row=soft and tppc_enabled=true')
    if out.get('tppc_qp_row', 'off') != 'off' and out.get('tppc_enabled') is not True:
        raise RuntimeError('stage5_set: tppc_qp_row needs tppc_enabled=true (and publish_task_preview=true)')
    if out.get('tppc_enabled') is True and out.get('publish_task_preview') is not True:
        raise RuntimeError('stage5_set: tppc_enabled=true needs publish_task_preview=true '
                           '(otherwise TPPC never sees a preview and stays inert)')
    return out


def _state_governor_params(p: dict, cond: dict) -> dict:
    """The SHP-2 overrides as {cbf_safety_filter parameter: value}; {} = the yaml as shipped."""
    out = {}
    sg = p['state_governor'].strip().lower()
    if sg:
        if sg not in ('true', 'false'):
            raise RuntimeError(f'state_governor:={sg}: expected true or false (or empty)')
        out['state_governor_enabled'] = sg == 'true'
    terms = p['state_governor_terms'].strip().lower()
    if terms:
        on = set() if terms == 'none' else {t.strip() for t in terms.split(',') if t.strip()}
        bad = on - set(_GOV_TERMS)
        if bad:
            raise RuntimeError(f'state_governor_terms:={terms}: unknown {sorted(bad)}; '
                               f'expected a subset of {",".join(_GOV_TERMS)} or none')
        for t in _GOV_TERMS:
            out[f'governor_{t}_enabled'] = t in on
    fx = p['state_governor_fix'].strip().lower()
    if fx:
        if fx not in ('true', 'false'):
            raise RuntimeError(f'state_governor_fix:={fx}: expected true or false (or empty)')
        out['state_governor_mode_fix'] = fx == 'true'
        out['governor_qdot_deadband'] = 0.02 if fx == 'true' else 0.0
    diag = p['state_governor_diag'].strip().lower()
    if diag not in ('true', 'false'):
        raise RuntimeError(f'state_governor_diag:={diag}: expected true or false')
    if diag == 'true':
        out['state_governor_diag'] = True
    clash = [k for k in out if k in json.dumps(cond.get('stack_args', {}), default=str)]
    if clash:
        raise RuntimeError(f'condition {p["condition"]!r} sets {clash} itself; its node-specific '
                           'value would override state_governor*:= silently')
    return out


def _launch(context):
    p = {k: LaunchConfiguration(k).perform(context) for k in _ARGS}
    cond_mod, sc = _simexp()
    cond = cond_mod.resolve(p['condition'], _parse_set(p['set']))
    paths = sc.default_paths()
    seed = int(p['seed'])
    scen, d_safe = (_resolve_scenario(p['scenario'], seed, sc, paths) if p['scenario']
                    else (None, None))
    motion = (p['motion'].strip().lower() or (scen['motion'] if scen else 'pentagon'))
    if motion not in ('pentagon', 'scenario', 'rl'):
        raise RuntimeError(f'motion:={motion}: expected pentagon, scenario or rl')
    if _stage5_params(p).get('nominal_source') == 'stamped' and motion != 'pentagon':
        # F-8-109: only pentagon_qddot_commander publishes the stamped nominal; with any
        # other commander the filter would brake on every tick (Stage 5 cells G09-G12).
        raise RuntimeError(f'stage5_set: nominal_source=stamped needs motion:=pentagon '
                           f'(motion:={motion} has no stamped nominal publisher)')
    if motion == 'scenario' and scen is None:
        raise RuntimeError('motion:=scenario needs scenario:=<name>')
    scene = p['scene'] or (scen['scene'] if scen else 'rig')
    episode_start = p['episode_start'].strip().lower() or 'legacy'
    if episode_start not in ('legacy', 'phase'):
        raise RuntimeError(f'episode_start:={episode_start}: expected legacy or phase')
    if episode_start == 'phase' and motion != 'pentagon':
        raise RuntimeError('episode_start:=phase needs motion:=pentagon (it aligns the birth with '
                           "pentagon_qddot_commander's curve)")
    phase_governor = p['phase_governor'].strip().lower()
    if phase_governor not in ('true', 'false'):
        raise RuntimeError(f'phase_governor:={phase_governor}: expected true or false')
    phase_governor = phase_governor == 'true'
    governor_ff = p['governor_feedforward'].strip().lower()
    if governor_ff not in ('original', 'consistent'):
        raise RuntimeError(f'governor_feedforward:={governor_ff}: expected original or consistent')
    reference = p['pentagon_reference'].strip().lower() or 'time'
    if reference not in ('time', 'obstacle_aware', 'deformed'):
        raise RuntimeError(f'pentagon_reference:={reference}: expected time, obstacle_aware or deformed')
    if reference != 'time':
        if motion != 'pentagon':
            raise RuntimeError(f'pentagon_reference:={reference} needs motion:=pentagon (got {motion})')
        if phase_governor or governor_ff != 'original':
            raise RuntimeError(f'pentagon_reference:={reference} replaces the phase governor: leave '
                               'phase_governor:=false and governor_feedforward:=original')
        if episode_start != 'legacy':
            raise RuntimeError(f'pentagon_reference:={reference} needs episode_start:=legacy (the phase '
                               'qualifier assumes a constant phase rate)')
    for prefix, owner in (('ref_', 'obstacle_aware'), ('def_', 'deformed')):
        if reference != owner and any(k.startswith(prefix) for k in _stage5_params(p)):
            raise RuntimeError(f'stage5_set: {prefix}* keys need pentagon_reference:={owner} (no other node '
                               'reads them)')
    if p['zone_task_fade'].strip():
        raise RuntimeError('zone_task_fade:= was renamed: use zone_task_fade_enabled:=true|false')
    zone_task_fade = p['zone_task_fade_enabled'].strip().lower()
    if zone_task_fade not in ('true', 'false'):
        raise RuntimeError(f'zone_task_fade_enabled:={zone_task_fade}: expected true or false')
    zone_task_fade = zone_task_fade == 'true'
    gov_params = _state_governor_params(p, cond)
    s5_params = _stage5_params(p)
    ffa = p['ff_armature_comp'].strip().lower()
    if ffa not in ('true', 'false'):
        raise RuntimeError(f'ff_armature_comp:={ffa}: expected true or false')
    # The plant's own armature (gz_fr3_plant builds the Gazebo URDF with this default).
    ff_armature = ([float(v) for v in sc.franka_simulation_utils()[1].ARMATURE]
                   if ffa == 'true' else None)
    duration = (float(p['duration_s']) if p['duration_s'] != ''
                else (scen['T'] if scen else 0.0))
    perception_mode = p['perception'].strip().lower()
    if perception_mode not in ('true', 'false', 'emulated'):
        raise RuntimeError(f'perception:={perception_mode}: expected true, false or emulated')
    if perception_mode == 'emulated' and scen is None:
        raise RuntimeError('perception:=emulated needs scenario:=<name> (it emulates from truth)')
    perception = perception_mode == 'true'          # the simulated camera chain
    rows = perception_mode != 'false'               # someone publishes per-link rows
    run_dir = p['run_dir'] or sc.make_run_dir(name=f'{p["scenario"] or motion}_{p["condition"]}'
                                                   f'_s{seed}')
    os.makedirs(run_dir, exist_ok=True)

    ctrl_yaml = sc.rt_controllers_yaml(run_dir)
    # The camera the world renders with and the one real_time_distance
    # back-projects with are the same file, whichever scene this is.
    scene_files = sc.scene_paths(scene, paths)
    obstacles = scen['obstacles'] if scen else []
    gz_world, _ = sc.franka_simulation_utils()
    world = sc.world_sdf(
        run_dir, scene=scene, depth_rate_hz=90.0,
        extra_models=gz_world.obstacle_models(obstacles),
        extra_world_plugins=[gz_world.scenario_obstacles_plugin(obstacles)] if obstacles else [])
    gui = p['gui'].lower() == 'true'
    # gui:=true has a display: give real_time_distance its window back
    # (config/sim/perception_sim.yaml turns it off for headless runs). The
    # scenario's Gazebo counterpart of cbf_scenarios' max_thresh lands here too.
    rtd_over = sc.deep_merge(dict(cond['perception']), scen['perception'] if scen else {})
    rtd_cfg = sc.perception_yaml(run_dir, sc.deep_merge(
        rtd_over, {'booleans': {'visualize': True}} if gui else {}))
    adapter_yaml = sc.depth_adapter_yaml(run_dir, scen['depth_adapter'] if scen else {})

    manifest = {
        'plant': 'gazebo', 'SIM': True,
        'git': sc.git_provenance(), 'run_dir': run_dir,
        'motion': motion, 'scenario': p['scenario'], 'seed': seed, 'duration_s': duration,
        'phase_governor': phase_governor, 'governor_feedforward': governor_ff,
        'pentagon_reference': reference,
        'zone_task_fade': zone_task_fade,
        'state_governor': gov_params,
        'stage5': s5_params,
        'ff_armature': ff_armature,
        'scenario_resolved': scen, 'perception': perception, 'perception_mode': perception_mode,
        'emulated_fps': float(p['emulated_fps']) if perception_mode == 'emulated' else None,
        'filter_cpu': p['filter_cpu'] or None,
        'scene': scene,
        **({'episode_start': {'mode': 'phase', 'start_phase': float(p['start_phase']),
                              'start_timeout_s': float(p['start_timeout_s']),
                              'start_track_err_max': float(p['start_track_err_max'])}}
           if episode_start == 'phase' else {}),
        'condition': cond['toggles'],
        'condition_description': cond['description'],
        'files': {'world': world, 'controllers': ctrl_yaml, 'perception_config': rtd_cfg,
                  'camera_extrinsics': scene_files['extrinsics'],
                  'depth_adapter': adapter_yaml},
    }
    with open(os.path.join(run_dir, 'run_manifest_sim.json'), 'w') as f:
        json.dump(manifest, f, indent=2, sort_keys=True, default=str)

    stack_args = dict(cond['stack_args'])
    stack_args.update({
        'external_plant': 'true',
        'use_fake_hardware': 'false',
        'pentagon_reference': reference,
        'motion_source': {'pentagon': 'pentagon', 'rl': 'rl', 'scenario': 'none'}[motion],
        'enable_camera': 'false',            # no RealSense driver: Gazebo is the camera
        'start_real_time_distance': 'true' if perception else 'false',
        'camera_extrinsics_yaml': scene_files['extrinsics'],
        'robot_config_yaml': rtd_cfg,
        'camera_depth_profile': '848x480x90',
        'rt_pin_cpu': '',                    # no isolcpus core to pin to in sim
        'start_move_group': 'false',         # the commander does not use it (ARCHITECTURE §12.3)
        'trajectory_overlay_window': 'false',
        'start_rosbag': 'false',             # its recorder is wall-time and records images
    })
    if motion == 'rl' and p['rl_onnx_model']:
        stack_args['rl_onnx_model'] = p['rl_onnx_model']

    fs_share = get_package_share_directory('franka_simulation')
    fe_share = get_package_share_directory('franka_experiments')
    actions = [
        LogInfo(msg=f'[gz_cbf_stack] SIM run -> {run_dir}  condition={p["condition"]}  '
                    f'motion={motion}  scenario={p["scenario"] or "-"}  seed={p["seed"]}'),
        SetEnvironmentVariable('FRANKA_LOGS_DIR', os.path.join(run_dir, 'logger')),
        SetParameter(name='use_sim_time', value=True),
        # Only pentagon_qddot_commander declares governor_enabled; every other node ignores it.
        SetParameter(name='governor_enabled', value=phase_governor),
        SetParameter(name='governor_feedforward', value=governor_ff),
        # Only cbf_safety_filter declares zone_task_fade_enabled; every other node ignores it.
        SetParameter(name='zone_task_fade_enabled', value=zone_task_fade),
        # SHP-2: only what was asked for; empty arguments emit nothing (yaml values stand).
        *[SetParameter(name=k, value=v) for k, v in gov_params.items()],
        # Stage 5: only what stage5_set:= asked for; empty emits nothing.
        *[SetParameter(name=k, value=v) for k, v in s5_params.items()],
        # Stage 5 extension, SIM-ONLY: qddot_to_torque (and, with torque_rate_rows, the
        # filter's torque-rate model) get the plant's rotor disks. Empty = nothing emitted.
        # As a YAML list STRING: launch_ros renders a Python list as '(a, b, ...)', which rcl
        # then types as a string (Stage 5 extension smoke cell Z00 died on exactly that).
        *([SetParameter(name='ff_armature', value='[' + ', '.join(repr(v) for v in ff_armature)
                        + ']')] if ff_armature else []),
        # experiment_logger's default-off truth columns (only the logger
        # declares these; every other node ignores an undeclared override)
        *([SetParameter(name='truth_topic', value='/sim/truth/cp_gaps'),
           SetParameter(name='truth_n_cp', value=11)] if scen is not None else []),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(fs_share, 'launch', 'gz_fr3_plant.launch.py')),
            launch_arguments={'world_sdf': world, 'controller_params': ctrl_yaml,
                              'run_dir': run_dir, 'gui': p['gui'],
                              'camera': 'true' if perception else 'false',
                              'depth_adapter_params': adapter_yaml,
                              'initial_q': ', '.join(str(v) for v in (scen['q0'] if scen else
                                                                      sc.Q0)),
                              'depth_seed': str(seed)}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(fe_share, 'launch',
                                                       'torque_control_stack.launch.py')),
            launch_arguments=stack_args.items()),
    ]
    reflex = Node(package='franka_simulation_experiments', executable='reflex_monitor',
                  name='reflex_monitor', output='log', additional_env=_ONE_THREAD,
                  parameters=[{'run_dir': run_dir,
                               'urdf_path': os.path.join(run_dir, 'fr3_rsp.urdf')}])
    supervisor = Node(package='franka_simulation_experiments', executable='episode_supervisor',
                      name='episode_supervisor', output='screen',
                      parameters=[{'run_dir': run_dir, 'duration_s': float(duration),
                                   'perception': rows,
                                   'start_offset_s': float(scen['start_offset_s'] if scen
                                                           else 0.0),
                                   **({'start_mode': 'phase',
                                       'start_phase': float(p['start_phase']),
                                       'start_timeout_s': float(p['start_timeout_s']),
                                       'start_track_err_max': float(p['start_track_err_max'])}
                                      if episode_start == 'phase' else {})}])
    if motion == 'scenario':
        actions.append(TimerAction(period=3.0, actions=[Node(
            package='franka_simulation_experiments', executable='scenario_commander',
            name='scenario_commander', output='log', additional_env=_ONE_THREAD,
            parameters=[{'nominal_json': json.dumps(scen['nominal']),
                         'q0': [float(v) for v in scen['q0']]}])]))
    if perception_mode == 'emulated':
        actions.append(TimerAction(period=3.0, actions=[Node(
            package='franka_simulation_experiments', executable='emulated_perception',
            name='emulated_perception', output='log', additional_env=_ONE_THREAD,
            parameters=[{'perception_config': rtd_cfg,
                         'urdf_path': os.path.join(run_dir, 'fr3_rsp.urdf'),
                         'obstacles_json': json.dumps(obstacles),
                         'fps': float(p['emulated_fps']),
                         'cam_noise': bool(scen['emulation'].get('cam_noise', False)),
                         'seed': seed}])]))
    if scen is not None:
        actions.append(TimerAction(period=3.0, actions=[Node(
            package='franka_simulation_experiments', executable='ground_truth_node',
            name='ground_truth', output='log', additional_env=_ONE_THREAD,
            parameters=[{'run_dir': run_dir, 'urdf_path': os.path.join(run_dir, 'fr3_rsp.urdf'),
                         'perception_config': paths['fr3_complete'], 'd_safe': d_safe,
                         'obstacles_json': json.dumps(obstacles)}])]))
    actions += [
        TimerAction(period=3.0, actions=[reflex]),
        TimerAction(period=3.0, actions=[supervisor]),
        RegisterEventHandler(OnProcessExit(target_action=supervisor, on_exit=[
            LogInfo(msg=f'[gz_cbf_stack] episode finished -> {run_dir}'),
            EmitEvent(event=Shutdown(reason='episode done'))])),
    ]
    if p['filter_cpu'].strip():
        actions.append(TimerAction(period=4.0, actions=[ExecuteProcess(
            cmd=[os.path.join(get_package_prefix('franka_simulation_experiments'), 'lib',
                              'franka_simulation_experiments', 'pin_process'),
                 '--cpu', p['filter_cpu'].strip(), '--pattern', 'cbf_safety_filter --ros-args'],
            output='screen', name='pin_filter')]))
    if p['record_bag'].lower() == 'true':
        actions.append(TimerAction(period=4.0, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o', os.path.join(run_dir, 'bag'),
                 *BAG_TOPICS], output='log', name='sim_bag', sigterm_timeout='30')]))
    # NOT wrapped in a scoped GroupAction: the stack starts its nodes from
    # TimerActions, which fire after a group's scope has been popped, and they
    # would lose both use_sim_time and FRANKA_LOGS_DIR (measured: the logger
    # then wrote into franka_experiments/franka_logs, next to hardware runs).
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in _ARGS.items()]
        + [OpaqueFunction(function=_launch)])
