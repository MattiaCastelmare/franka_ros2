"""Torque control stack — FR3 robot (acceleration-space pipeline).

Complete launch for the joint-torque control pipeline.

Pipeline:
  [Perception]     RealSense camera driver
  [Distance est.]  real_time_distance       →  /cbf/per_link_distances
  [Motion gen.]    pentagon_qddot_commander →  /NS_1/qddot_nom   (q̈_nom)
                   or rl_policy_commander   →  /NS_1/qddot_nom   (motion_source:=rl)
  [CBF filter]     cbf_safety_filter        →  /NS_1/qddot_safe  (safe q̈)
  [Dynamics conv.] qddot_to_torque          →  /NS_1/torque_cmd  (τ = M·q̈ + C·q̇)
  [Execution]      rt_torque_controller      ←  /NS_1/torque_cmd  →  hardware  (adds g(q))

Startup sequence (delays relative to launch time)
--------------------------------------------------
  t = 0                      franka bringup  (robot driver + joint_state_broadcaster)
  t = 1 s                    world → fr3_link0 static TF (identity)
  t = camera_delay_s         RealSense camera driver  (if enable_camera)
  t = 1 s                    camera extrinsics static TF  (if enable_camera)
  t = camera_delay_s + 3 s   image republisher  (if enable_camera)
  t = 2 s                    cbf_safety_filter + qddot_to_torque  (pre-init before RT loop)
  t = 2 s                    real_time_distance  (pre-init: trimesh loading before RT loop)
  t = control_delay          rt_torque_controller spawner  (RT 1 kHz loop starts here)
  t = control_delay + 2 s    motion generator (pentagon_qddot_commander | rl_policy_commander)

Examples
--------
.. code-block:: bash

    # Full stack (camera + distance estimation, default):
    ros2 launch franka_experiments torque_control_stack.launch.py

    # Without camera / distance (minimal, trajectory only):
    ros2 launch franka_experiments torque_control_stack.launch.py \\
        enable_camera:=false start_real_time_distance:=false

    # Fake hardware (simulation):
    ros2 launch franka_experiments torque_control_stack.launch.py use_fake_hardware:=true

    # Safe-RL policy instead of the pentagon path (see franka_sim_to_real_implementation_status.md).
    # A cautious first run on real hardware: derate the policy to 30% authority.
    ros2 launch franka_experiments torque_control_stack.launch.py \\
        motion_source:=rl start_move_group:=false rl_action_scale:=0.3

    # ── Obstacle PREDICTION: avoid proportionally to the obstacle's speed ──
    # Tracking publishes the 3D velocity; the CBF consumes it instead of the
    # scalar residual. Each switch alone is a no-op, so both are needed.
    ros2 launch franka_experiments torque_control_stack.launch.py \\
        obstacle_tracking:=true obstacle_velocity_source:=tracker

    # ── Everything on: prediction + uncertainty margin + lateral evasion ──
    # With lateral_evasion the arm steps SIDEWAYS out of the swept volume when
    # its own acceleration box says it cannot null the closing rate in time.
    ros2 launch franka_experiments torque_control_stack.launch.py \\
        obstacle_tracking:=true obstacle_velocity_source:=tracker \\
        lateral_evasion:=true uncertainty_margin:=true

    # ── END-TO-END SIMULATION, no robot and no camera ──────────────────────
    # Fake hardware, depth replayed from a bag, and a synthetic sphere shuttled
    # through the workspace so the whole avoidance chain actually fires. The
    # arm moves away from something that is not there -- never run this with a
    # person nearby.
    ros2 launch franka_experiments torque_control_stack.launch.py \\
        use_fake_hardware:=true enable_camera:=false \\
        depth_bag:=$(ros2 pkg prefix franka_experiments)/../../src/franka_experiments/rosbag/arm_complex \\
        sim_obstacle:=true obstacle_tracking:=true \\
        obstacle_velocity_source:=tracker lateral_evasion:=true
"""

import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from franka_experiments.utils.config import (
    load_franka_config_defaults,
    load_launch_defaults,
)
from franka_experiments.utils.launch_support import (
    declare_robot_args,
    declare_rt_torque_args,
    pick_controllers_yaml,
    resolve_controller_manager_name,
    rviz_config_for_namespace,
)

# ── Defaults (single source of truth) ────────────────────────────────────────
_LAUNCH_DEFAULTS, _ = load_launch_defaults()
_BRINGUP_DEFAULTS, _ = load_franka_config_defaults()
_DEFAULTS = {**_LAUNCH_DEFAULTS, **_BRINGUP_DEFAULTS}

# NumPy ships its own OpenBLAS, whose worker pool BUSY-WAITS instead of
# sleeping: on this 24-core box pentagon_qddot_commander was measured at 588%
# CPU with six threads pegged at ~95% while the node's own thread used 10.7%.
# Every matrix in this stack is 7x7 or smaller, where a thread pool is pure
# overhead, and the spinners sit on the P-cores next to the SCHED_FIFO thread
# of ros2_control_node -- cache thrash and thermal throttling on the one core
# that must not miss a 1 ms deadline.  One thread per node is both faster here
# and quieter for the RT loop.
_SINGLE_THREAD_BLAS = {
    'OPENBLAS_NUM_THREADS': '1',
    'OMP_NUM_THREADS': '1',
    'MKL_NUM_THREADS': '1',
    'NUMEXPR_NUM_THREADS': '1',
}

_ALL_PARAMS = [
    'namespace', 'use_fake_hardware', 'robot_ip', 'arm_id',
    'fake_sensor_commands', 'load_gripper', 'controllers_yaml',
    'gazebo', 'lpf_alpha', 'tau_max_scale',
    'control_spawner_delay_s', 'rt_pin_cpu',
    'enable_camera', 'camera_extrinsics_yaml', 'camera_link_extrinsics_yaml', 'camera_delay_s',
    'camera_depth_profile', 'camera_align_depth',
    'start_real_time_distance', 'publish_overlay_image',
    'obstacle_tracking', 'obstacle_velocity_source', 'lateral_evasion', 'outrun_evasion',
    'livelock_escape', 'latency_compensation',
    'zone_ladder', 'obstacle_velocity_normal_guard', 'obstacle_identity_guard',
    'uncertainty_margin', 'sim_obstacle', 'depth_bag',
    'start_rosbag', 'rosbag_output_dir', 'rosbag_delay_s',
    'multi_obstacle_k', 'vobs_in_hdot', 'velocity_standoff',
    'iso_enabled', 'iso_mode', 'iso_ssm_speed_rows', 'iso_monitor_enabled',
    'torque_iso_monitor_delay_s', 'link_speed_max', 'retreat_cap_max_speed',
    'start_iso_evidence_logger', 'torque_iso_evidence_delay_s',
    'iso_evidence_dir', 'iso_evidence_run_name',
    'start_experiment_logger', 'experiment_logger_delay_s',
    'start_trajectory_viz', 'trajectory_overlay_window',
    'trajectory_trail_seconds', 'start_trajectory_markers',
    'start_rviz', 'trajectory_viz_delay_s',
    'start_move_group',
    'motion_source', 'rl_onnx_model', 'rl_sim_config', 'rl_target_xyz',
    'rl_target_sequence', 'rl_action_scale', 'isolation_test', 'external_plant',
    'phase_governor', 'governor_feedforward', 'pentagon_reference', 'publish_task_preview',
    'zone_task_fade_enabled',
    'cbf_param_overrides',
    'robot_config_yaml', 'torque_command_topic', 'controller_spawner_timeout_s',
    'torque_dynamics_delay_s', 'torque_rtd_delay_s', 'torque_commander_extra_delay_s',
    'torque_world_tf_delay_s', 'torque_camera_tf_delay_s',
    'torque_image_republisher_extra_delay_s',
    'torque_finger_pub_delay_s', 'torque_finger_pub_rate_hz',
]


def _as_bool(x: str) -> bool:
    return str(x).strip().lower() in ('1', 'true', 'yes', 'y', 'on')


def _cbf_param_overrides(raw: str) -> list:
    """``'k=v;k=v'`` -> ``[{k: v, ...}]``, or ``[]`` when empty.

    An escape hatch for the ABLATION HARNESS, not for operation. Every knob the
    stack exposes on purpose has its own launch argument above, with a
    description and a default in launch_defaults.yaml; this one takes any key of
    ``utils.config.CBF_PARAM_SPEC`` and hands it to the node as an ordinary ROS
    parameter, so a run can turn off a mechanism that was never given a flag
    (``enable_go_around``, ``retreat_cap_enabled``, ``state_governor_enabled``)
    without editing the installed fr3_control.yaml — i.e. without changing what
    the NEXT run reads.

    Values are parsed as YAML, so ``false``/``0.0``/``8`` arrive as bool/float/
    int rather than as strings; the node's own ``declare_from_spec`` then
    type-checks and bounds-checks every one of them and REFUSES to start on a
    key it does not know. That is the validation this helper deliberately does
    not duplicate.

    Empty (the default) returns ``[]``, so the parameter list is byte-identical
    to the one before this argument existed — which is what
    test_torque_stack_external_plant_off_identical.py pins.
    """
    import yaml
    out = {}
    for kv in [x for x in str(raw).replace(',', ';').split(';') if x.strip()]:
        if '=' not in kv:
            raise RuntimeError(f'cbf_param_overrides: expected key=value, got {kv!r}')
        k, v = kv.split('=', 1)
        out[k.strip()] = yaml.safe_load(v.strip())
    return [out] if out else []


def _speed_ceiling_overrides(p) -> list:
    """The PFL / reduced-speed ceilings, as ROS parameters, or nothing.

    Step 9 of the ISO roadmap bounds the worst case that survives every
    software layer: ``link_speed_max`` must not exceed ``iso_v_pfl``, and the
    ordering invariant ``retreat_cap_max_speed < link_speed_max`` has to
    survive that. ``cbf_safety_filter`` RAISES at construction when the first
    is violated with ``iso_enabled`` on — it does not clamp silently, because a
    ceiling that quietly moves is not a ceiling.

    So the two values stay in fr3_control.yaml at their non-ISO numbers (with
    the flags off, output is bit-identical to before the ISO layer existed) and
    are overridden HERE, from the command line, when the operator asks for one:

        ros2 launch ... iso_enabled:=true link_speed_max:=0.68 \
                        retreat_cap_max_speed:=0.60

    An empty string means "leave the YAML alone", which is the default for both.
    """
    out = {}
    for key in ('link_speed_max', 'retreat_cap_max_speed'):
        raw = str(p.get(key, '')).strip()
        if raw:
            out[key] = float(raw)
    return [out] if out else []


def _as_float_list(x: str):
    """Parse ``'[0.4, 0.0, 0.45]'`` / ``'0.4,0.0,0.45'`` → list[float] ([] if empty)."""
    s = str(x).strip().strip('[]')
    if not s:
        return []
    return [float(v) for v in s.replace(';', ',').split(',') if v.strip()]


def _profile_fps(profile: str) -> float | None:
    """The fps out of a RealSense profile string, e.g. ``848x480x90`` -> 90.0.

    THE SINGLE SOURCE OF TRUTH for the perception rate. Two consumers size
    windows and gates with it — `distance.depth_rate_hz` in the perception
    config and `obstacle_input_rate_hz` in the control config — and a rate that
    is written down three times is a rate that will disagree with itself after
    the next profile change. So it is parsed from the profile here and pushed
    into both, and each consumer still MEASURES its own stream and says so if
    the claim turns out to be false.

    ``None`` when the profile is empty (the driver picks) or unparseable, which
    leaves each config's own value in place.
    """
    parts = str(profile).strip().lower().split('x')
    if len(parts) != 3:
        return None
    try:
        fps = float(parts[2])
    except ValueError:
        return None
    return fps if 1.0 <= fps <= 1000.0 else None


def _profile_wh(profile: str) -> tuple[int, int] | tuple[None, None]:
    """The (width, height) out of a RealSense profile string, e.g. ``848x480x90``.

    Feeds trajectory_overlay's window size, so that viewer opens at the SAME
    on-screen size as real_time_distance's — which auto-sizes to this same
    depth stream — even though trajectory_overlay draws on the color stream,
    whose own resolution the driver picks independently. ``(None, None)`` when
    the profile is empty or unparseable, which leaves the window at the color
    frame's native resolution.
    """
    parts = str(profile).strip().lower().split('x')
    if len(parts) != 3:
        return None, None
    try:
        w, h = int(parts[0]), int(parts[1])
    except ValueError:
        return None, None
    return (w, h) if w > 0 and h > 0 else (None, None)


def _rtd_config_with_overrides(path: str, *, tracking: bool,
                               sim_obstacle: bool,
                               depth_rate_hz: float | None = None,
                               visualize: bool | None = None) -> str:
    """Return ``path``, or a copy of it with the two perception switches forced.

    ``real_time_distance`` reads its perception configuration from a YAML rather
    than from ROS parameters — the blocks are nested dictionaries that
    ``utils.params`` cannot express. That is the right shape for the file and
    the wrong shape for a launch argument, so this bridges the two.

    ``depth_rate_hz`` comes from the camera profile (see :func:`_profile_fps`)
    and is written into ``distance.depth_rate_hz``, which is what sizes every
    frame-counted perception threshold before the stream has been measured.

    ``visualize`` forces ``booleans.visualize`` (the OpenCV window) when not
    None — a headless bag replay must not try to open one.

    Returns the ORIGINAL path when nothing has to be forced, so the common case
    touches no filesystem and the node reads exactly the installed file.
    """
    if not (tracking or sim_obstacle or depth_rate_hz or visualize is not None):
        return path
    import os
    import tempfile
    with open(path) as f:
        cfg = yaml.safe_load(f)
    if tracking:
        cfg.setdefault('tracking', {})['enabled'] = True
    if sim_obstacle:
        cfg.setdefault('sim_obstacle', {})['enabled'] = True
    if depth_rate_hz:
        cfg.setdefault('distance', {})['depth_rate_hz'] = float(depth_rate_hz)
    if visualize is not None:
        cfg.setdefault('booleans', {})['visualize'] = bool(visualize)
    out = os.path.join(tempfile.gettempdir(),
                       f'fr3_complete_launch_{os.getpid()}.yaml')
    with open(out, 'w') as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    return out


def _bag_topics(bag: str) -> set:
    """Topic names recorded in a rosbag2 directory (empty if unreadable)."""
    import os
    try:
        with open(os.path.join(bag, 'metadata.yaml')) as f:
            info = (yaml.safe_load(f) or {}).get('rosbag2_bagfile_information', {})
        return {t['topic_metadata']['name'] for t in info.get('topics_with_message_count', [])}
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return set()


def _depth_source_topics(bag: str, depth: str, info: str) -> tuple[str, str]:
    """The (image, camera_info) pair to replay: the RAW depth stream when the
    bag has it, else the aligned one the older bags carry.

    Raw first because it is what real_time_distance consumes live — 848x480 at
    the camera's native rate. The aligned stream is re-projected onto the colour
    camera (1280x720) and published at the COLOUR rate (30 Hz), so a replay of
    it exercises a different resolution, a different rate and a different
    intrinsic matrix than the robot ever sees.
    """
    if depth in _bag_topics(bag):
        return depth, info
    return ('/camera/camera/aligned_depth_to_color/image_raw',
            '/camera/camera/aligned_depth_to_color/camera_info')


def _depth_bag_player(bag: str, cfg_path: str):
    """``ros2 bag play`` restricted to the DEPTH stream, or ``None``.

    Only the depth image and its camera_info are played, and both are remapped
    onto the topics the config names. TF and joint states are deliberately NOT
    replayed: they must come from the robot that is actually running, or the
    mask would be built for one pose while the arm is in another — which is not
    a degraded measurement, it is a wrong one, and it is wrong in the direction
    of thinking the workspace is emptier than it is. (bag_replay.launch.py is
    the other case: it replays TF and joints TOGETHER with the depth they were
    recorded with, and no robot.)

    ``--loop`` because the point is to keep the depth stream alive for as long
    as the stack runs, not to reproduce one recording end to end.
    """
    if not bag:
        return None
    with open(cfg_path) as f:
        topics = (yaml.safe_load(f) or {}).get('topics', {}) or {}
    depth = topics.get('depth_image', '/camera/camera/depth/image_rect_raw')
    info = topics.get('depth_camera_info', '/camera/camera/depth/camera_info')
    src_depth, src_info = _depth_source_topics(bag, depth, info)
    cmd = ['ros2', 'bag', 'play', bag, '--loop', '--topics', src_depth, src_info]
    if (src_depth, src_info) != (depth, info):
        cmd += ['--remap', f'{src_depth}:={depth}', f'{src_info}:={info}']
    return ExecuteProcess(cmd=cmd, output='screen')


def _cbf_parameters(p) -> list:
    """cbf_safety_filter's ROS parameters from the launch arguments.

    A function so bag_replay.launch.py runs the filter with EXACTLY the
    parameters the live stack gives it, rather than a copy that drifts.

    These are ordinary ROS parameters, so they override the YAML without
    rewriting it — declare_from_spec reads the parameter back after declaring
    it with the YAML value as the default.
    """
    fps = _profile_fps(p['camera_depth_profile'])
    return [{
        'robot_config_path':        p['robot_config_yaml'],
        'obstacle_velocity_source': p['obstacle_velocity_source'],
        'enable_lateral_evasion':   _as_bool(p['lateral_evasion']),
        'enable_outrun_evasion':    _as_bool(p['outrun_evasion']),
        # The perception rate, from the camera profile — the one place it
        # is written down. It sizes the evidence gates behind v_obs until
        # the filter has measured the distance stream itself; a stream that
        # does not match says so in a WARN and the gates are re-derived.
        **({'obstacle_input_rate_hz': fps} if fps else {}),
        'enable_livelock_escape':   _as_bool(p['livelock_escape']),
        'enable_latency_compensation': _as_bool(p['latency_compensation']),
        'enable_uncertainty_margin': _as_bool(p['uncertainty_margin']),
        'enable_zone_ladder':       _as_bool(p['zone_ladder']),
        # The zone ladder's TASK FADE only (SHP-1); passed ONLY when set, so an
        # unset argument leaves fr3_control.yaml's default (OFF since
        # 2026-11-24) and any global SetParameter of an including launch file
        # (gz_cbf_stack) in force. .get: bag_replay / ball_closed_loop build
        # their own p.
        **({'zone_task_fade_enabled': _as_bool(p['zone_task_fade_enabled'])}
           if str(p.get('zone_task_fade_enabled', '')).strip() else {}),
        'enable_vobs_in_hdot':      _as_bool(p['vobs_in_hdot']),
        'enable_velocity_standoff': _as_bool(p['velocity_standoff']),
        # ── ISO 10218-1/-2:2025 layer ────────────────────────────────
        # All four default FALSE in launch_defaults.yaml: with them off
        # the filter's numerical output is exactly what it was before
        # the ISO layer existed. iso_enabled is the master flag; the
        # other three do nothing without it.
        'iso_enabled':          _as_bool(p['iso_enabled']),
        'iso_mode':             str(p['iso_mode']),
        'iso_ssm_speed_rows':   _as_bool(p['iso_ssm_speed_rows']),
        'iso_monitor_enabled':  _as_bool(p['iso_monitor_enabled']),
    }, *_speed_ceiling_overrides(p), {
        # A launch BOOL onto a threshold parameter: the guard's "off" state
        # is 0.0 rad, and exposing the angle on the command line would
        # invite tuning a number whose right value is a property of the
        # depth sensor, not of the run. 0.15 rad is derived in
        # fr3_control.yaml; change it there if the hardware says so.
        'obstacle_velocity_normal_rot_max':
            (0.15 if _as_bool(p['obstacle_velocity_normal_guard']) else 0.0),
        # Same bool-onto-a-threshold shape, and for the same reason: the
        # guard's "off" state is 0.0 m, and the right value of the jump
        # floor is a property of the depth sensor's argmin noise, not of
        # the run. 0.10 m is derived in fr3_control.yaml.
        'obstacle_velocity_identity_jump':
            (0.10 if _as_bool(p['obstacle_identity_guard']) else 0.0),
    }, *_cbf_param_overrides(p.get('cbf_param_overrides', ''))]


def _launch_all(context):
    p = {k: LaunchConfiguration(k).perform(context) for k in _ALL_PARAMS}

    use_fake     = _as_bool(p['use_fake_hardware'])
    start_camera = _as_bool(p['enable_camera'])
    start_rtd    = _as_bool(p['start_real_time_distance'])

    control_delay   = float(p['control_spawner_delay_s'])
    dynamics_delay  = float(p['torque_dynamics_delay_s'])  # cbf + qddot_to_torque pre-init (before RT loop)
    rtd_delay       = float(p['torque_rtd_delay_s'])       # real_time_distance pre-init (trimesh before RT loop)
    commander_delay = control_delay + float(p['torque_commander_extra_delay_s'])

    # ── Build controller YAML for rt_torque_controller ────────────────────────
    # The controller listens on torque_cmd — the direct output of qddot_to_torque.
    rt_params = dict(
        is_real=not use_fake,
        arm_id=p['arm_id'],
        controller_type='torque',
        torque_command_topic=p['torque_command_topic'],
        gazebo=p['gazebo'],
        lpf_alpha=float(p['lpf_alpha']),
        tau_max_scale=float(p['tau_max_scale']),
    )
    controllers_yaml = pick_controllers_yaml(p['controllers_yaml'], use_fake, rt_params)
    cm_name          = resolve_controller_manager_name(p['namespace'])

    # ── [Execution] franka bringup + rt_torque_controller ────────────────────
    franka_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py',
        ]).perform(context)),
        launch_arguments={
            'arm_id':               p['arm_id'],
            'robot_ip':             p['robot_ip'],
            'namespace':            p['namespace'],
            'use_fake_hardware':    p['use_fake_hardware'],
            'fake_sensor_commands': p['fake_sensor_commands'],
            'load_gripper':         p['load_gripper'],
            'controllers_yaml':     controllers_yaml,
        }.items(),
    )

    controller_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['rt_torque_controller',
                   '--controller-manager', cm_name,
                   '--controller-manager-timeout',
                   str(int(float(p['controller_spawner_timeout_s'])))],
        output='screen',
    )

    # ── [RT] pin the control loop onto the isolated core ─────────────────────
    # isolcpus=2,3 only EMPTIES those cores; nothing lands on them until asked.
    # Without this the SCHED_FIFO thread of ros2_control_node was measured on
    # CPU5, sharing a P-core with the OpenBLAS spinners and free to migrate onto
    # CPU4, whose iwlwifi/nvme IRQs produce 6 ms stalls -- six missed FCI
    # deadlines in a row, i.e. communication_constraints_violation.
    # Only the one FF thread is moved; see scripts/pin_rt_thread.sh for why.
    # Set rt_pin_cpu:='' to disable (e.g. on a machine without isolcpus).
    rt_pin_cpu = str(p['rt_pin_cpu']).strip()
    pin_rt_thread = ExecuteProcess(
        # 'bash <script>' rather than executing it directly: setuptools
        # data_files does not preserve the executable bit on install.
        cmd=['bash', PathJoinSubstitution([
            FindPackageShare('franka_experiments'), 'scripts', 'pin_rt_thread.sh',
        ]), rt_pin_cpu, '60'],
        output='screen',
        shell=False,
    )

    # world → base static TF (identity).  robot_state_publisher already
    # publishes base → fr3_link0 (identity); publishing world → fr3_link0
    # here would give fr3_link0 two parents, orphaning 'base' and splitting
    # the TF tree — which breaks move_group's frame transforms (FK error -21).
    # world → base → fr3_link0 keeps a single connected tree.
    world_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_robot_base_tf',
        output='log',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
            '--frame-id', 'world',
            '--child-frame-id', 'base',
        ],
    )

    actions = [
        LogInfo(msg=[
            '[torque_stack] accel-space pipeline'
            '  arm=', p['arm_id'],
            '  ip=', p['robot_ip'],
            '  fake=', p['use_fake_hardware'],
        ]),
        # external_plant: someone else provides the robot -- robot_state_publisher,
        # the controller_manager in <namespace> and joint_state_broadcaster (the
        # Gazebo replica, franka_simulation_experiments). Only the bringup
        # include is dropped; the rt_torque_controller spawner below still runs,
        # against that controller_manager. Off by default, so a hardware run is
        # exactly what it was before this argument existed.
        (LogInfo(msg='[torque_stack] [Execution]       franka bringup SKIPPED '
                     '(external_plant:=true: the caller provides the robot)')
         if _as_bool(p['external_plant']) else franka_launch),
        TimerAction(period=float(p['torque_world_tf_delay_s']),
                    actions=[world_tf_node]),
        TimerAction(period=control_delay, actions=[controller_spawner]),
    ]

    # ── [ISO layer] preflight, BEFORE the controller spawner ──────────────────
    # iso_enabled:=true is a CLAIM — that the separation-distance constants were
    # measured and that the layers enforcing the bound are running. Every one of
    # those can be false while the YAML still parses, and the failure mode is
    # the worst kind: the stack comes up, the logs say ISO, and the numbers are
    # the placeholders somebody typed as an example.
    #
    # Run synchronously, at t = 0, and abort the whole launch on a non-zero
    # exit. Deliberately BEFORE the spawner: the point is that the RT loop never
    # starts, not that it starts and is stopped.
    if _as_bool(p['iso_enabled']):
        preflight = ExecuteProcess(
            cmd=['python3',
                 PathJoinSubstitution([FindPackageShare('franka_experiments'),
                                       'scripts', 'iso_preflight_check.py']),
                 '--config',
                 PathJoinSubstitution([FindPackageShare('franka_experiments'),
                                       'config', 'fr3_control.yaml'])],
            output='screen',
            on_exit=[LogInfo(msg='[torque_stack] [ISO layer]      preflight done')],
        )
        actions.insert(0, RegisterEventHandler(OnProcessExit(
            target_action=preflight,
            on_exit=lambda event, context: (
                [] if event.returncode == 0 else
                [LogInfo(msg='[torque_stack] [ISO layer]      PREFLIGHT FAILED '
                             '— aborting the launch'),
                 Shutdown(reason='iso_preflight_check failed')]))))
        actions.insert(0, preflight)
        actions.insert(0, LogInfo(
            msg='[torque_stack] [ISO layer]      iso_preflight_check running '
                '(iso_enabled:=true)'))
    if rt_pin_cpu:
        # Start alongside the spawner, not after it: the script polls for the
        # FF thread anyway (up to 60 s), so starting early costs nothing. An
        # added delay here left the RT thread unpinned for 1+ s right as it
        # begins the 1 kHz FCI loop -- exactly the window that produced
        # communication_constraints_violation (thread free to land on a busy
        # core before ever being pinned).
        actions.append(TimerAction(period=control_delay,
                                   actions=[pin_rt_thread]))
        actions.append(LogInfo(msg=['[torque_stack] [RT pinning]     '
                                    'ros2_control_node FF thread -> CPU',
                                    rt_pin_cpu]))
    else:
        actions.append(LogInfo(
            msg='[torque_stack] [RT pinning]     DISABLED (rt_pin_cpu empty)'))

    # ── [MoveIt] move_group — planning services for the commander ────────────
    # pentagon_qddot_commander generates its pentagon via MoveIt's compute_fk /
    # compute_cartesian_path services, served by move_group.  It must run in
    # the robot namespace: the bringup's robot_state_publisher publishes TF on
    # /<ns>/tf and joint states on /<ns>/joint_states, and move_group needs
    # both (FK answers in fr3_link0 require the base→fr3_link0 transform).
    if _as_bool(p['start_move_group']):
        move_group_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('franka_fr3_moveit_config'), 'launch',
                'move_group.launch.py',
            ]).perform(context)),
            launch_arguments={
                'robot_ip':             p['robot_ip'],
                'namespace':            p['namespace'] or '/',
                'use_fake_hardware':    p['use_fake_hardware'],
                'fake_sensor_commands': p['fake_sensor_commands'],
                # hand:=true always: the commander's EE frame is fr3_hand_tcp,
                # same convention as the qddot_to_torque dynamics model.
                'load_gripper':         'true',
            }.items(),
        )
        actions.append(move_group_launch)
        actions.append(LogInfo(msg='[torque_stack] [MoveIt]          move_group ENABLED'))
        if str(p['motion_source']).strip().lower() == 'rl':
            # Not auto-disabled: start_move_group is an explicit user argument
            # and silently ignoring it would be worse than a wasted node.
            actions.append(LogInfo(
                msg='[torque_stack] [MoveIt]          NOTE: motion_source:=rl '
                    'does not use move_group — pass start_move_group:=false to '
                    'save the startup cost'))
    else:
        actions.append(LogInfo(msg='[torque_stack] [MoveIt]          move_group DISABLED — '
                                   'pentagon_qddot_commander will publish zeros until '
                                   'move_group is started manually'))

    # ── [MoveIt] Finger joint state publisher ─────────────────────────────────
    # move_group is launched with load_gripper:=true so its URDF includes
    # fr3_finger_joint1/2, but joint_state_broadcaster only publishes the 7 arm
    # joints. PlanningSceneMonitor warns "Missing fr3_finger_joint1" in a loop.
    # MoveIt's CurrentStateMonitor merges per-joint updates from multiple
    # messages on the same topic, so publishing the two finger joints separately
    # at zero is sufficient — no need to merge into a single 9-joint message.
    js_topic = f'/{p["namespace"]}/joint_states' if p['namespace'] else '/joint_states'
    finger_state_publisher = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', js_topic,
            'sensor_msgs/msg/JointState',
            '{name: [fr3_finger_joint1, fr3_finger_joint2],'
            ' position: [0.0, 0.0], velocity: [0.0, 0.0], effort: [0.0, 0.0]}',
            '--rate', str(float(p['torque_finger_pub_rate_hz'])),
        ],
        output='log',
        name='finger_state_publisher',
    )
    actions.append(TimerAction(period=float(p['torque_finger_pub_delay_s']),
                               actions=[finger_state_publisher]))
    actions.append(LogInfo(msg='[torque_stack] [MoveIt]          finger_state_publisher ENABLED'))

    # ── [Perception] RealSense camera ─────────────────────────────────────────
    if start_camera:
        cam_delay = float(p['camera_delay_s'])

        # Depth profile PINNED. With no profile rs_launch.py lets librealsense
        # pick, and on this rig it picked 15 fps: the July bags and today's
        # live tracker lines both show dt=66.7 ms. That is one frame period of
        # extra sampling wait and a 62 ms camera hop (measured, scripts/
        # latency_budget.py) against 13 ms at 30 fps — the single largest item
        # in the blind time a fast obstacle can exploit. Empty = leave the
        # driver's choice alone.
        cam_args = {}
        profile = str(p['camera_depth_profile']).strip()
        if profile:
            cam_args['depth_module.depth_profile'] = profile
        # Driver default is align_depth.enable:=false — without this,
        # /camera/camera/aligned_depth_to_color/* never gets published.
        align_depth = _as_bool(p['camera_align_depth'])
        cam_args['align_depth.enable'] = 'true' if align_depth else 'false'
        realsense_driver = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py',
            ]).perform(context)),
            launch_arguments=cam_args.items(),
        )
        actions.append(TimerAction(period=cam_delay, actions=[realsense_driver]))
        actions.append(LogInfo(msg=f'[torque_stack] [Perception]      RealSense depth profile: '
                                   f'{profile or "driver default"}, align_depth={align_depth}'))

        image_republisher = Node(
            package='franka_simulation',
            executable='image_publisher',
            name='image_republisher',
            output='log',
        )
        actions.append(TimerAction(
            period=cam_delay + float(p['torque_image_republisher_extra_delay_s']),
            actions=[image_republisher]))

        # TF publisher: base → camera_link (connects the RealSense TF sub-tree
        # to the robot tree). Uses camera_link_extrinsics.yaml, NOT the same
        # file as real_time_distance — those serve different purposes:
        #   camera_extrinsics.yaml     → base→camera_color_optical_frame (calibration
        #                                 used by real_time_distance for depth projection)
        #   camera_link_extrinsics.yaml → base→camera_link (used here for TF tree
        #                                 so MoveIt can transform from any camera frame)
        link_ext_path = p['camera_link_extrinsics_yaml']
        with open(link_ext_path, 'r') as f:
            link_ext = yaml.safe_load(f)
        t_link = link_ext['translation']
        r_link = link_ext['rotation']
        camera_tf_node = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_extrinsics_tf',
            output='log',
            arguments=[
                '--x',  str(t_link['x']), '--y',  str(t_link['y']), '--z',  str(t_link['z']),
                '--qx', str(r_link['x']), '--qy', str(r_link['y']),
                '--qz', str(r_link['z']), '--qw', str(r_link['w']),
                '--frame-id', link_ext['parent_frame'],
                '--child-frame-id', link_ext['child_frame'],
            ],
        )
        actions.append(TimerAction(period=float(p['torque_camera_tf_delay_s']),
                                   actions=[camera_tf_node]))
        actions.append(LogInfo(msg=['[torque_stack] [Perception]      camera ENABLED '
                                    '(delay=', str(cam_delay), 's)']))
    else:
        actions.append(LogInfo(msg='[torque_stack] [Perception]      camera DISABLED'))

    # ── [Distance estimation] real_time_distance ──────────────────────────────
    if start_rtd:
        # The tracking / sim switches live in the ROBOT CONFIG (one file for
        # every perception knob), but a launch argument has to be able to flip
        # them without editing an installed YAML. So when either is asked for,
        # the config is rewritten ONCE into the log directory with those two
        # keys overridden and the node is pointed at the copy.
        #
        # A copy rather than an in-place edit, and only when a switch is
        # actually set: the shipped file must stay the thing that describes the
        # default behaviour, and `git diff` after a launch must be empty.
        rtd_config = _rtd_config_with_overrides(
            p['robot_config_yaml'],
            tracking=_as_bool(p['obstacle_tracking']),
            sim_obstacle=_as_bool(p['sim_obstacle']),
            depth_rate_hz=_profile_fps(p['camera_depth_profile']),
        )
        real_time_distance_node = Node(
            package='franka_experiments',
            executable='real_time_distance',
            name='real_time_distance',
            output='log',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[{
                'robot_config_path':      rtd_config,
                'camera_extrinsics_path': p['camera_extrinsics_yaml'],
                # Obstacle rows per control point, one per cluster; overrides
                # perception.multi_obstacle_k in fr3_control.yaml (0 = YAML).
                'multi_obstacle_k':       int(p['multi_obstacle_k']),
                # The picture in the 'Robot + closest distance' window, as a
                # topic, for recording it without a screen grabber. OFF by
                # default: it is a bgr8 frame per vis tick whether or not
                # anyone subscribes.
                'publish_overlay_image':  _as_bool(p['publish_overlay_image']),
            }],
        )
        actions.append(TimerAction(period=rtd_delay, actions=[real_time_distance_node]))
        bag_player = _depth_bag_player(p['depth_bag'], p['robot_config_yaml'])
        if bag_player is not None:
            # After the node, so no frame is published into the void while
            # trimesh is still loading.
            actions.append(TimerAction(period=rtd_delay + 3.0,
                                       actions=[bag_player]))
            actions.append(LogInfo(msg=['[torque_stack] [Perception]      '
                                        'DEPTH FROM BAG: ', p['depth_bag']]))
        actions.append(LogInfo(msg=['[torque_stack] [Distance est.]   real_time_distance ENABLED '
                                    '(delay=', str(rtd_delay), 's)']))
    else:
        actions.append(LogInfo(msg='[torque_stack] [Distance est.]   real_time_distance DISABLED'))

    # ── [CBF safety filter] cbf_safety_filter ────────────────────────────────
    # Reads /NS_1/qddot_nom, applies acceleration-space CBF QP, publishes
    # /NS_1/qddot_safe.  qddot_to_torque converts qddot_safe → torque_cmd.
    cbf_node = Node(
        package='franka_experiments',
        executable='cbf_safety_filter',
        name='cbf_safety_filter',
        # 'both', not 'screen': the CBFDIAG line carries vobs=, nrot=, hhold=
        # and the active-row counts — the only record of WHY the arm moved the
        # way it did — and with 'screen' it existed solely in whichever
        # terminal the operator happened to be looking at. A static-obstacle
        # oscillation is diagnosed from those fields after the fact or not at
        # all, so they belong in ~/.ros/log/<run>/launch.log too.
        output='both',
        additional_env=_SINGLE_THREAD_BLAS,
        parameters=_cbf_parameters(p),
    )
    # qddot_to_torque subscribes directly to qddot_safe (the CBF-filtered
    # acceleration) and converts it to torque — no remap needed.
    qddot_to_torque_node = Node(
        package='franka_experiments',
        executable='qddot_to_torque',
        name='qddot_to_torque',
        output='screen',
        additional_env=_SINGLE_THREAD_BLAS,
    )
    actions.append(TimerAction(period=dynamics_delay,
                               actions=[cbf_node, qddot_to_torque_node]))
    actions.append(LogInfo(msg=['[torque_stack] [CBF filter]      cbf_safety_filter + qddot_to_torque'
                                ' (delay=', str(dynamics_delay), 's)']))

    # ── [ISO layer] iso_safety_monitor ────────────────────────────────────────
    # The SECOND channel: it watches the same geometry the QP does, from outside
    # the QP, and latches a NON-SAFETY-RATED stop when a control point crosses
    # its separation-distance bound. The filter brakes on it and the commander
    # holds the phase on it; this node publishes no command of its own.
    #
    # Started AFTER real_time_distance so the first tick already has distances,
    # and with the same single-thread BLAS env as every other numpy node in the
    # stack — an OpenBLAS that spawns a thread per core turns a 100 Hz Python
    # loop into a scheduling problem (see tools/rt-tuning).
    if _as_bool(p['iso_monitor_enabled']):
        if not _as_bool(p['iso_enabled']):
            raise RuntimeError(
                'iso_monitor_enabled:=true needs iso_enabled:=true — the monitor '
                'reads the same iso_* block the filter does, and starting it '
                'against a filter that is ignoring that block gives two channels '
                'with two different ideas of where the bound is.')
        iso_monitor_node = Node(
            package='franka_experiments',
            executable='iso_safety_monitor',
            name='iso_safety_monitor',
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[{
                'iso_enabled':         True,
                'iso_mode':            str(p['iso_mode']),
                'iso_monitor_enabled': True,
                'robot_config_path':   p['robot_config_yaml'],
            }, *_speed_ceiling_overrides(p)],
        )
        actions.append(TimerAction(period=float(p['torque_iso_monitor_delay_s']),
                                   actions=[iso_monitor_node]))
        actions.append(LogInfo(msg=[
            '[torque_stack] [ISO layer]      iso_safety_monitor ENABLED '
            '(delay=', str(p['torque_iso_monitor_delay_s']), 's) — NON-SAFETY-RATED, '
            'see franka_experiments/SAFETY.md']))
    else:
        actions.append(LogInfo(
            msg='[torque_stack] [ISO layer]      iso_safety_monitor DISABLED'))

    # ── [ISO layer] iso_evidence_logger ───────────────────────────────────────
    # A passive observer: it subscribes, computes and writes, and publishes
    # nothing, so it cannot affect the control path. Independent of iso_enabled
    # on purpose — with the layer off it still records what the CURRENT system
    # would and would not have satisfied, which is the only way to find out.
    if _as_bool(p['start_iso_evidence_logger']):
        evidence_node = Node(
            package='franka_experiments',
            executable='iso_evidence_logger',
            name='iso_evidence_logger',
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[{
                'output_dir': str(p['iso_evidence_dir']),
                'run_name':   str(p['iso_evidence_run_name']),
                'robot_config_path': p['robot_config_yaml'],
            }, *_speed_ceiling_overrides(p)],
        )
        actions.append(TimerAction(period=float(p['torque_iso_evidence_delay_s']),
                                   actions=[evidence_node]))
        actions.append(LogInfo(msg=[
            '[torque_stack] [ISO layer]      iso_evidence_logger ENABLED -> ',
            str(p['iso_evidence_dir'])]))

    # ── [Motion generation] one q̈_nom source — never two ─────────────────────
    # Both sources publish /NS_1/qddot_nom and would fight for the topic, so
    # motion_source selects exactly one:
    #   'pentagon' — analytic path + avoidance-first shaping (default)
    #   'rl'       — ONNX Safe-RL policy trained in franka_sim against this same
    #                CBF filter (franka_sim_to_real_implementation_status.md, Step 3)
    # The downstream chain (cbf_safety_filter → qddot_to_torque → controller) is
    # identical in both cases: the safety certificate does not depend on who
    # generates the nominal acceleration.
    motion_source = str(p['motion_source']).strip().lower()
    #   'none'     — the CALLER publishes it (the Gazebo scenario commander in
    #                franka_simulation_experiments). Still exactly one source.
    if motion_source not in ('pentagon', 'rl', 'none'):
        raise RuntimeError(
            f'motion_source="{motion_source}" — expected "pentagon", "rl" '
            'or "none"')

    if motion_source == 'rl':
        # Only non-empty overrides are passed: forwarding '' would override a
        # working node default with an invalid path. Left unset,
        #   onnx_model → the newest .onnx under franka_sim/models, resolved by
        #                utils.rl_policy.find_latest_model and logged at WARN
        #                (an implicitly chosen policy is never quiet);
        #   sim_config → the config.yaml frozen next to that model by train.py,
        #                which is the config the run actually used.
        # Both resolve through the franka_sim SOURCE checkout, which this
        # package's --symlink-install install still points back into.
        rl_params = {
            'action_scale': float(p['rl_action_scale']),
            'target_xyz':   _as_float_list(p['rl_target_xyz']) or [0.45, 0.0, 0.45],
        }
        if p['rl_onnx_model']:
            rl_params['onnx_model'] = p['rl_onnx_model']
        if p['rl_sim_config']:
            rl_params['sim_config'] = p['rl_sim_config']
        seq = _as_float_list(p['rl_target_sequence'])
        if seq:
            rl_params['target_sequence'] = seq
        commander_node = Node(
            package='franka_experiments',
            executable='rl_policy_commander',
            name='rl_policy_commander',
            namespace=p['namespace'],
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[rl_params],
        )
        commander_label = 'rl_policy_commander (ONNX Safe-RL policy)'
    else:
        # Runs in the robot namespace so its relative MoveIt service clients
        # (compute_fk, compute_cartesian_path) resolve to move_group above.
        # Its topics are absolute (/NS_1/…) and unaffected by the namespace.
        # pentagon_reference picks the phase law only: 'time' = the shipped commander; 'obstacle_aware'
        # / 'deformed' = its subclasses (R7, R9, opt-in). Same node name and topics.
        reference = p['pentagon_reference'].strip().lower() or 'time'
        commanders = {'time': 'pentagon_qddot_commander', 'obstacle_aware': 'obstacle_aware_commander',
                      'deformed': 'path_deform_commander'}
        if reference not in commanders:
            raise RuntimeError(f'pentagon_reference="{reference}" — expected one of {sorted(commanders)}')
        # B2 / F-8-239: the commander's task preview feeds the filter's TPPC. Empty = node default (off), so
        # the parameter list is unchanged. TPPC asked for through cbf_param_overrides without the preview
        # would stay inert (w = 0) without saying so: refuse it, as gz_cbf_stack's stage5_set does.
        preview_arg = p['publish_task_preview'].strip()
        preview_on = _as_bool(preview_arg)
        if preview_arg and preview_arg.lower() not in ('true', 'false'):
            raise RuntimeError(f'publish_task_preview="{preview_arg}" — expected true or false (or empty)')
        overrides = (_cbf_param_overrides(p.get('cbf_param_overrides', '')) or [{}])[0]
        if overrides.get('tppc_enabled') is True and not preview_on:
            raise RuntimeError('cbf_param_overrides: tppc_enabled=true needs publish_task_preview:=true '
                               '(otherwise TPPC never sees a preview and stays inert)')
        commander_node = Node(
            package='franka_experiments',
            executable=commanders[reference],
            name='pentagon_qddot_commander',
            namespace=p['namespace'],
            # 'both', for the same reason as cbf_safety_filter: the governor's
            # startup line and its `phase governor throttling (sigma=…)`
            # warnings are the record of what the PHASE did, and a run where
            # the reference ran away from the arm cannot be read back without
            # them. On 'screen' they lived only in the operator's terminal —
            # the 2026-09-22 static-obstacle run had to be reconstructed by
            # differencing `s` against `time` in the CSV to find out whether
            # the governor had engaged at all.
            output='both',
            additional_env=_SINGLE_THREAD_BLAS,
            # Path geometry (centre / shape / radius) is NOT set here: the node
            # reads it from config/fr3_control.yaml (params: path_center_xyz,
            # path_type, path_radius) as its declare_parameter defaults. Launch
            # files carry wiring, not tunables.
            #
            # isolation_test IS threaded through explicitly (as a real bool,
            # not the raw LaunchConfiguration string) because it defaults to
            # False on the node itself and nothing else in this launch file
            # ever set it — a run that does not pass isolation_test:=true is
            # therefore identical to before this argument existed.
            #
            # phase_governor / governor_feedforward: passed ONLY when set, so an
            # unset argument leaves the node's own defaults (governor OFF since
            # 2026-11-24, feedforward 'original') and any global SetParameter of
            # an including launch file (gz_cbf_stack) in force.
            parameters=[{'isolation_test': _as_bool(p['isolation_test']),
                         **({'governor_enabled': _as_bool(p['phase_governor'])}
                            if p['phase_governor'].strip() else {}),
                         **({'governor_feedforward': p['governor_feedforward'].strip().lower()}
                            if p['governor_feedforward'].strip() else {}),
                         **({'publish_task_preview': preview_on} if preview_arg else {})}],
        )
        commander_label = commanders[reference] + (
            '' if reference == 'time' else ' (experiment, as pentagon_qddot_commander)')
    if motion_source == 'none':
        actions.append(LogInfo(
            msg='[torque_stack] [Motion gen.]     NONE (motion_source:=none: the '
                'caller publishes /NS_1/qddot_nom)'))
    else:
        actions.append(TimerAction(period=commander_delay, actions=[commander_node]))
        actions.append(LogInfo(msg=['[torque_stack] [Motion gen.]     ', commander_label,
                                    ' (delay=', str(commander_delay), 's)']))

    # ── Experiment logger ─────────────────────────────────────────────────────
    if _as_bool(p['start_experiment_logger']):
        experiment_logger_node = Node(
            package='franka_experiments',
            executable='experiment_logger',
            name='experiment_logger',
            output='screen',
        )
        actions.append(TimerAction(
            period=float(p['experiment_logger_delay_s']),
            actions=[experiment_logger_node],
        ))
        actions.append(LogInfo(msg='[torque_stack] [Logging]         experiment_logger ENABLED'))
    else:
        actions.append(LogInfo(msg='[torque_stack] [Logging]         experiment_logger DISABLED'))

    # ── Trajectory overlay: commanded path (red) vs real EE (blue) ───────────
    # Two viewers of the same two topics, two flags. The image overlay is the
    # default: it answers the tracking question over the live picture of the
    # arm, and re-checks camera_extrinsics.yaml — the calibration the safety
    # pipeline subtracts the robot mask with — every frame, for free. The marker
    # node answers the same question in 3-D, for when there is no camera.
    #
    # Both nodes are cheap and useful headless (their topics can be recorded);
    # the GUIs are neither, so the window and rviz2 have flags of their own. On
    # a machine with isolated RT cores that is not a formality: neither is
    # pinned, so on a loaded box they compete with everything that is not on the
    # isolated set. Turn them off for measurement runs.
    if _as_bool(p['start_trajectory_viz']):
        show_window = _as_bool(p['trajectory_overlay_window'])
        win_w, win_h = _profile_wh(p['camera_depth_profile'])
        traj_overlay_params = {
            # The SAME file real_time_distance projects with, on purpose:
            # two viewers of one calibration must not be able to disagree.
            'camera_extrinsics_path': p['camera_extrinsics_yaml'],
            'trail_seconds': float(p['trajectory_trail_seconds']),
            'show_window': show_window,
        }
        if win_w is not None:
            # Matches real_time_distance's window, which auto-sizes to this
            # same depth profile — see _profile_wh.
            traj_overlay_params['window_width'] = win_w
            traj_overlay_params['window_height'] = win_h
        traj_overlay_node = Node(
            package='franka_experiments',
            executable='trajectory_overlay_node',
            name='trajectory_overlay',
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[traj_overlay_params],
        )
        actions.append(TimerAction(
            period=float(p['trajectory_viz_delay_s']),
            actions=[traj_overlay_node],
        ))
        actions.append(LogInfo(
            msg=f'[torque_stack] [Viz]             trajectory_overlay ENABLED '
                f'(red = commanded P(s), blue = measured EE, '
                f'{float(p["trajectory_trail_seconds"]):.1f} s trail, '
                f'window {"ON" if show_window else "OFF"})'))
        if not start_camera:
            actions.append(LogInfo(
                msg='[torque_stack] [Viz]             trajectory_overlay has NO '
                    'CAMERA (enable_camera:=false): it will wait for frames and '
                    'draw nothing'))
    else:
        actions.append(LogInfo(
            msg='[torque_stack] [Viz]             trajectory_overlay DISABLED'))

    if _as_bool(p['start_trajectory_markers']):
        traj_viz_node = Node(
            package='franka_experiments',
            executable='trajectory_visualization_node',
            name='trajectory_visualization',
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
        )
        actions.append(TimerAction(
            period=float(p['trajectory_viz_delay_s']),
            actions=[traj_viz_node],
        ))
        actions.append(LogInfo(
            msg='[torque_stack] [Viz]             trajectory_visualization '
                'ENABLED (the same traces as RViz markers)'))
        if _as_bool(p['start_rviz']):
            rviz_node = Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                # In the bringup namespace so /tf and /tf_static resolve to the
                # tree robot_state_publisher actually publishes on. The config's
                # own topics stay absolute and are retargeted below.
                namespace=p['namespace'],
                arguments=['-d', rviz_config_for_namespace(p['namespace'])],
                output='log',
            )
            actions.append(TimerAction(
                period=float(p['trajectory_viz_delay_s']),
                actions=[rviz_node],
            ))
            actions.append(LogInfo(
                msg='[torque_stack] [Viz]             rviz2 ENABLED'))
        else:
            actions.append(LogInfo(
                msg='[torque_stack] [Viz]             rviz2 DISABLED '
                    '(markers still published)'))
    else:
        actions.append(LogInfo(
            msg='[torque_stack] [Viz]             trajectory_visualization DISABLED'))

    # ── [Recording] everything bag_replay.launch.py and ball_throw_eval.py need ──
    # Raw depth (what the robot sees), colour + aligned depth (ground truth for
    # a coloured object), TF, the FAST joint states the CBF reads, and the
    # pipeline's outputs. zstd per file: 90 Hz raw depth plus colour fill a
    # disk in minutes otherwise.
    if _as_bool(p['start_rosbag']):
        import os as _os, time as _time
        out = str(p['rosbag_output_dir']).strip() or _os.path.expanduser(
            _time.strftime('~/ros2_bags/rosbag_%Y%m%d_%H%M%S'))
        topics = [
            '/camera/camera/depth/image_rect_raw', '/camera/camera/depth/camera_info',
            '/camera/camera/depth/metadata',
            '/camera/camera/color/image_raw', '/camera/camera/color/camera_info',
            '/camera/camera/aligned_depth_to_color/image_raw',
            '/camera/camera/aligned_depth_to_color/camera_info',
            '/camera/camera/extrinsics/depth_to_color',
            '/tf', '/tf_static',
            '/NS_1/joint_states', '/NS_1/franka/joint_states',
            '/NS_1/qddot_nom', '/NS_1/qddot_safe', '/NS_1/torque_cmd', '/NS_1/cbf_status',
            '/NS_1/ee_actual', '/NS_1/ee_desired',
            '/cbf/per_link_distances',
        ]
        recorder = ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', out,
                 '--compression-mode', 'file', '--compression-format', 'zstd', *topics],
            output='screen', name='rosbag_record',
            # FILE compression runs at shutdown and a 90 s run is ~20 GB raw:
            # launch's default 5 s SIGTERM escalation killed it mid-compression
            # on 2026-09-30 (no metadata.yaml, a truncated .zstd). Let it finish.
            sigterm_timeout='600', sigkill_timeout='600')
        actions.append(TimerAction(period=rtd_delay + float(p['rosbag_delay_s']),
                                   actions=[recorder]))
        actions.append(LogInfo(msg=f'[torque_stack] [Recording]       rosbag -> {out}'))

    return actions


def generate_launch_description():
    return LaunchDescription(
        declare_robot_args(_DEFAULTS)
        + declare_rt_torque_args(_DEFAULTS)
        + [
            DeclareLaunchArgument(
                'control_spawner_delay_s',
                default_value=str(_DEFAULTS.get('control_spawner_delay_s', '10.0')),
                description='Seconds before spawning rt_torque_controller'),
            DeclareLaunchArgument(
                'enable_camera',
                default_value=_DEFAULTS.get('enable_camera', 'true'),
                description='Start RealSense camera driver and image republisher'),
            DeclareLaunchArgument(
                'camera_extrinsics_yaml',
                default_value=PathJoinSubstitution([
                    FindPackageShare('franka_experiments'),
                    'config', 'camera_extrinsics.yaml',
                ]),
                description='Path to camera_extrinsics.yaml (base→camera_color_optical_frame, used by real_time_distance)'),
            DeclareLaunchArgument(
                'camera_link_extrinsics_yaml',
                default_value=PathJoinSubstitution([
                    FindPackageShare('franka_experiments'),
                    'config', 'camera_link_extrinsics.yaml',
                ]),
                description='Path to camera_link_extrinsics.yaml (base→camera_link, used by static TF publisher)'),
            DeclareLaunchArgument(
                'camera_delay_s',
                default_value=str(_DEFAULTS.get('camera_delay_s', '0.0')),
                description='Seconds before launching camera pipeline'),
            DeclareLaunchArgument(
                'camera_depth_profile',
                default_value=str(_DEFAULTS.get('camera_depth_profile', '')),
                description='RealSense depth_module.depth_profile, e.g. 848x480x30. '
                            'Empty = driver default (measured to fall back to 15 fps)'),
            DeclareLaunchArgument(
                'camera_align_depth',
                default_value=str(_DEFAULTS.get('camera_align_depth', 'true')),
                description='RealSense align_depth.enable. Driver default is false, which '
                            'means /camera/camera/aligned_depth_to_color/* is never published'),
            DeclareLaunchArgument(
                'start_real_time_distance',
                default_value=_DEFAULTS.get('start_real_time_distance', 'true'),
                description='Start real_time_distance node'),
            DeclareLaunchArgument(
                'publish_overlay_image',
                default_value=str(_DEFAULTS.get('publish_overlay_image',
                                                'false')),
                description='Publish the real_time_distance overlay — exactly '
                            'what its OpenCV window shows — on '
                            '/real_time_distance/overlay_image, so it can be '
                            'recorded into a bag. The window itself is '
                            'independent (booleans.visualize in the robot '
                            'config)'),
            DeclareLaunchArgument(
                'start_experiment_logger',
                default_value=str(_DEFAULTS.get('start_experiment_logger', 'true')),
                description='Start experiment logger automatically'),
            DeclareLaunchArgument(
                'experiment_logger_delay_s',
                default_value=str(_DEFAULTS.get('experiment_logger_delay_s', '2.0')),
                description='Seconds before launching experiment_logger'),
            DeclareLaunchArgument(
                'start_trajectory_viz',
                default_value=str(_DEFAULTS.get('start_trajectory_viz', 'true')),
                description='Draw the EE trajectory on the scene camera image: '
                            'red = the path P(s) the commander is asking for, '
                            'blue = where the end effector actually is, both as '
                            'short fading trails. Needs enable_camera'),
            DeclareLaunchArgument(
                'trajectory_overlay_window',
                default_value=str(_DEFAULTS.get('trajectory_overlay_window',
                                                'true')),
                description='Open an OpenCV window on the overlay. Turn OFF for '
                            'measurement runs: it is a GUI process and is not '
                            'pinned away from the RT cores. The annotated image '
                            'is published either way'),
            DeclareLaunchArgument(
                'trajectory_trail_seconds',
                default_value=str(_DEFAULTS.get('trajectory_trail_seconds',
                                                '2.0')),
                description='[s] how long a point stays on the overlay before '
                            'it fades out. 0 = never (the trails then grow for '
                            'the whole run)'),
            DeclareLaunchArgument(
                'start_trajectory_markers',
                default_value=str(_DEFAULTS.get('start_trajectory_markers',
                                                'false')),
                description='Also publish the same two traces as an RViz '
                            'MarkerArray (trajectory_visualization_node)'),
            DeclareLaunchArgument(
                'start_rviz',
                default_value=str(_DEFAULTS.get('start_rviz', 'false')),
                description='Open rviz2 on those markers. Requires '
                            'start_trajectory_markers. Turn OFF for measurement '
                            'runs: rviz2 is a GUI process and is not pinned '
                            'away from the RT cores'),
            DeclareLaunchArgument(
                'trajectory_viz_delay_s',
                default_value=str(_DEFAULTS.get('trajectory_viz_delay_s', '3.0')),
                description='Seconds before launching the overlay, the markers '
                            'and rviz2'),
            DeclareLaunchArgument(
                'start_move_group',
                default_value=str(_DEFAULTS.get('start_move_group', 'true')),
                description='Start move_group (MoveIt planning services used by '
                            'pentagon_qddot_commander; not needed for '
                            'motion_source:=rl)'),

            # ── Motion source: pentagon (default) | rl ─────────────────────────
            DeclareLaunchArgument(
                'motion_source',
                default_value=_DEFAULTS.get('motion_source', 'pentagon'),
                description="Which node publishes q̈_nom: 'pentagon' "
                            "(analytic path) or 'rl' (ONNX Safe-RL policy)"),
            # ── Harness plumbing, ported from the Oct-2026 stack ───────
            # Not in launch_defaults.yaml on purpose, like isolation_test: a
            # run that does not pass it is the hardware stack, unchanged.
            DeclareLaunchArgument(
                'external_plant',
                default_value='false',
                description='Do not include franka_bringup: the caller provides '
                            'robot_state_publisher, the controller_manager in '
                            '<namespace> and joint_state_broadcaster (the Gazebo '
                            'plant). rt_torque_controller is still spawned here'),
            DeclareLaunchArgument(
                'cbf_param_overrides',
                default_value='',
                description='Ablation harness only: "key=value;key=value" passed '
                            'to cbf_safety_filter as ROS parameters, for keys of '
                            'CBF_PARAM_SPEC that have no launch argument of their '
                            'own. The node bounds-checks them and refuses to '
                            'start on an unknown key. Empty = the YAML alone'),
            DeclareLaunchArgument(
                'rl_onnx_model',
                default_value=_DEFAULTS.get('rl_onnx_model', ''),
                description='Path to the exported .onnx actor. Empty = '
                            'auto-discover the newest model in franka_sim/models'),
            DeclareLaunchArgument(
                'rl_sim_config',
                default_value=_DEFAULTS.get('rl_sim_config', ''),
                description='Path to the franka_sim config.yaml the policy was '
                            'trained with. Empty = the config frozen next to the model'),
            DeclareLaunchArgument(
                'rl_target_xyz',
                default_value=str(_DEFAULTS.get('rl_target_xyz', '[0.45, 0.0, 0.45]')),
                description='[m] reach target in fr3_link0, as "x,y,z"'),
            DeclareLaunchArgument(
                'rl_target_sequence',
                default_value=str(_DEFAULTS.get('rl_target_sequence', '')),
                description='Flat "x,y,z, x,y,z, …" list of targets visited in '
                            'order (overrides rl_target_xyz)'),
            DeclareLaunchArgument(
                'rl_action_scale',
                default_value=str(_DEFAULTS.get('rl_action_scale', '1.0')),
                description='Derate in (0,1] applied to the policy output: '
                            'q̈_nom = a·q̈_max·action_scale. Use 0.3 for a first run'),
            # pentagon_qddot_commander's TEMPORARY per-joint step-response
            # diagnostic (see that node's isolation_test parameter and
            # _tick_isolation): sweeps joints 1-7 in turn, 2 s each, with a
            # 0.4 rad raised-cosine bump, then self-stops. Off by default —
            # not wired to any fr3_control.yaml/launch_defaults.yaml value on
            # purpose, so this arg can never silently change a default run.
            DeclareLaunchArgument(
                'isolation_test',
                default_value='false',
                description='pentagon_qddot_commander: run the joint-by-joint '
                            'isolation/step-response diagnostic instead of the '
                            'normal pentagon trajectory. Self-terminating '
                            '(14 s, 7 joints x 2 s)'),
            # pentagon_qddot_commander's proximity phase governor (CMD-3). Empty =
            # the node default: OFF since 2026-11-24 (Gazebo A/B/C campaign
            # governor_abc_20261123; NOT yet validated on the real robot).
            DeclareLaunchArgument(
                'phase_governor',
                default_value='',
                description='pentagon_qddot_commander governor_enabled: true = '
                            'phase governor on; false or empty = off (node default)'),
            DeclareLaunchArgument(
                'governor_feedforward',
                default_value='',
                description='pentagon_qddot_commander governor_feedforward: '
                            'original (F-3-3) | consistent (F-3-3 corrected); '
                            'empty = node default (original)'),
            DeclareLaunchArgument(
                'publish_task_preview',
                default_value='',
                description='motion_source:=pentagon only. true = the commander publishes the '
                            'task preview (/NS_1/task_preview) that TPPC needs (B2, F-8-239); '
                            'false or empty = off (node default). Required when '
                            'cbf_param_overrides sets tppc_enabled=true'),
            DeclareLaunchArgument(
                'pentagon_reference',
                default_value='time',
                description='motion_source:=pentagon only. time = the shipped commander (phase '
                            'advances with time); obstacle_aware = obstacle_aware_commander (R7: the '
                            'reference waits for an obstacle and skips a blocked arc); deformed = '
                            'path_deform_commander (R9: the path goes around the obstacle). '
                            'SIMULATION-tested only'),
            # cbf_safety_filter's zone-ladder task fade (SHP-1). Empty = the
            # fr3_control.yaml default: OFF since 2026-11-24 (Gazebo A/B study
            # zone_fade_ab_20261124; NOT yet validated on the real robot). Row
            # gains and slack multipliers of the ladder are not affected.
            DeclareLaunchArgument(
                'zone_task_fade_enabled',
                default_value='',
                description='cbf_safety_filter zone_task_fade_enabled: true = '
                            'zone-ladder nominal fade on; false or empty = off '
                            '(fr3_control.yaml default)'),

            # ── Wiring / sequencing (defaults in config/launch_defaults.yaml) ──
            DeclareLaunchArgument(
                'robot_config_yaml',
                default_value=PathJoinSubstitution([
                    FindPackageShare('franka_experiments'),
                    'config', 'fr3_complete.yaml',
                ]),
                description='Path to fr3_complete.yaml (robot/mesh/distance config '
                            'loaded by real_time_distance)'),
            # ── Obstacle tracking / prediction / evasion ──────────
            # One switch each, all defaulting to today's behaviour, so a run
            # that names none of them is byte-for-byte the pre-tracker stack.
            DeclareLaunchArgument(
                'obstacle_tracking',
                default_value=str(_DEFAULTS.get('obstacle_tracking', 'false')),
                description='Cluster + Kalman-track obstacles in '
                            'real_time_distance and publish their 3D velocity '
                            'on LinkDistance. On its own it only adds fields '
                            'nobody reads - pair it with '
                            'obstacle_velocity_source:=tracker'),
            DeclareLaunchArgument(
                'obstacle_velocity_source',
                default_value=str(_DEFAULTS.get('obstacle_velocity_source',
                                                'residual')),
                description='Where the CBF v_obs comes from: residual (the '
                            'scalar a^T qdot - ddot, EMA at 0.7) or tracker '
                            '(n_hat^T v from the Kalman track). tracker '
                            'REQUIRES obstacle_tracking:=true'),
            DeclareLaunchArgument(
                'lateral_evasion',
                default_value=str(_DEFAULTS.get('lateral_evasion', 'false')),
                description='Step SIDEWAYS out of the swept volume when the '
                            'acceleration box says the closing rate cannot be '
                            'nulled before the gap reaches zero. Needs a '
                            'tracked velocity to have a direction at all'),
            DeclareLaunchArgument(
                'outrun_evasion',
                default_value=str(_DEFAULTS.get('outrun_evasion', 'false')),
                description='Step aside toward the fastest direction orthogonal '
                            'to v_obs when the joint velocity box says the '
                            'obstacle cannot be outrun along the normal '
                            '(cbf_safety_filter enable_outrun_evasion)'),
            DeclareLaunchArgument(
                'livelock_escape',
                default_value=str(_DEFAULTS.get('livelock_escape', 'false')),
                description='When the QP has been bending the nominal while the '
                            'arm stands still for livelock_stall_s, nudge it '
                            'tangentially in the barrier nullspace (bounded, '
                            'logged; cbf_safety_filter enable_livelock_escape)'),
            DeclareLaunchArgument(
                'zone_ladder',
                default_value=str(_DEFAULTS.get('zone_ladder', 'false')),
                description='Four rungs on the obstacle gap (notice/active/'
                            'priority/hold) scheduling the HOCBF gains, the '
                            'slack priority and whether the trajectory runs at '
                            'all; boundaries are multiples of d_safe '
                            '(zone_r_*). Below zone_r_hold*d_safe the TASK is suspended and '
                            'the nominal becomes a braking command (only with '
                            'zone_task_fade_enabled:=true, off by default); the barrier '
                            'rows keep full authority, so this is not a freeze '
                            '(cbf_safety_filter enable_zone_ladder)'),
            DeclareLaunchArgument(
                'multi_obstacle_k',
                default_value=str(_DEFAULTS.get('multi_obstacle_k', '0')),
                description='Obstacle rows per control point, one per cluster '
                            '(real_time_distance multi_obstacle_k). 1 = single '
                            'nearest point as before; 0 = use fr3_control.yaml'),
            DeclareLaunchArgument(
                'vobs_in_hdot',
                default_value=str(_DEFAULTS.get('vobs_in_hdot', 'false')),
                description='Tracked obstacle velocity inside hdot, signed, on '
                            'rows with a confirmed track (cbf_safety_filter '
                            'enable_vobs_in_hdot). REQUIRES obstacle_tracking:=true'),
            DeclareLaunchArgument(
                'velocity_standoff',
                default_value=str(_DEFAULTS.get('velocity_standoff', 'false')),
                description='Move the obstacle barrier out in proportion to the '
                            'estimated closing speed: d_safe + time_s * v_app '
                            '(cbf_safety_filter enable_velocity_standoff). '
                            'Watch hstd= in CBFDIAG'),

            # ── ISO 10218-1/-2:2025 layer ─────────────────────────────────────
            # Every one of these is FALSE by default. The ISO layer adds no
            # behaviour and changes no number until iso_enabled is asked for;
            # see SAFETY.md for what is and is not claimed when it is.
            DeclareLaunchArgument(
                'iso_enabled',
                default_value=str(_DEFAULTS.get('iso_enabled', 'false')),
                description='Master flag for the ISO 10218 layer: the d_safe '
                            'floor (C+Z_d+Z_r), the PFL speed ceiling, the '
                            'braking-authority fault and the ISO fields on '
                            'cbf_status. NOT a certified safety function — '
                            'read franka_experiments/SAFETY.md first'),
            DeclareLaunchArgument(
                'iso_mode',
                default_value=str(_DEFAULTS.get('iso_mode', 'automatic')),
                description="'automatic' or 'reduced'. 'reduced' adds a TCP "
                            'speed row at iso_tcp_reduced_speed (250 mm/s). '
                            'Needs iso_enabled:=true'),
            DeclareLaunchArgument(
                'iso_ssm_speed_rows',
                default_value=str(_DEFAULTS.get('iso_ssm_speed_rows', 'false')),
                description='Drive the task-space speed rows from the ISO '
                            '10218-2 Annex L separation-distance bound instead '
                            'of the heuristic gap/blind-time cap. Needs '
                            'iso_enabled:=true'),
            DeclareLaunchArgument(
                'iso_monitor_enabled',
                default_value=str(_DEFAULTS.get('iso_monitor_enabled', 'false')),
                description='Start iso_safety_monitor: an independent SSM '
                            'channel that latches a NON-SAFETY-RATED stop when '
                            'a control point exceeds its separation-distance '
                            'speed cap. Needs iso_enabled:=true'),
            DeclareLaunchArgument(
                'torque_iso_monitor_delay_s',
                default_value=str(_DEFAULTS.get('torque_iso_monitor_delay_s', '3.0')),
                description='Seconds before launching iso_safety_monitor '
                            '(after real_time_distance)'),
            DeclareLaunchArgument(
                'start_iso_evidence_logger',
                default_value=str(_DEFAULTS.get('start_iso_evidence_logger', 'false')),
                description='Record ISO evidence (TCP/control-point speed, '
                            'separation margin d-S_p, stop timing, saturation) '
                            'to a run directory. Passive: it subscribes and '
                            'writes, it publishes nothing, and it evaluates the '
                            'ISO criteria whether or not iso_enabled is true'),
            DeclareLaunchArgument(
                'torque_iso_evidence_delay_s',
                default_value=str(_DEFAULTS.get('torque_iso_evidence_delay_s', '3.0')),
                description='Seconds before launching iso_evidence_logger'),
            DeclareLaunchArgument(
                'iso_evidence_dir',
                default_value=str(_DEFAULTS.get('iso_evidence_dir',
                                                '~/franka_iso_evidence')),
                description='Root directory for ISO evidence runs'),
            DeclareLaunchArgument(
                'iso_evidence_run_name',
                default_value=str(_DEFAULTS.get('iso_evidence_run_name', 'run')),
                description='Name appended to the evidence run directory'),
            DeclareLaunchArgument(
                'link_speed_max',
                default_value=str(_DEFAULTS.get('link_speed_max', '')),
                description='[m/s] override the flat task-space speed ceiling '
                            'from fr3_control.yaml. Empty = leave the YAML '
                            'alone. With iso_enabled:=true the filter REFUSES '
                            'to start unless this is <= iso_v_pfl'),
            DeclareLaunchArgument(
                'retreat_cap_max_speed',
                default_value=str(_DEFAULTS.get('retreat_cap_max_speed', '')),
                description='[m/s] override the retreat-cap ceiling from '
                            'fr3_control.yaml. Empty = leave the YAML alone. '
                            'Must stay strictly below link_speed_max'),
            DeclareLaunchArgument(
                'obstacle_velocity_normal_guard',
                default_value=str(_DEFAULTS.get(
                    'obstacle_velocity_normal_guard', 'false')),
                description='Discard a residual v_obs frame when the contact '
                            'normal rotated more than 0.15 rad between the two '
                            'frames it differences, i.e. the nearest obstacle '
                            'point hopped to another surface patch. Aimed at '
                            'the closing speed fabricated on a STATIC obstacle; '
                            'watch nrot= in CBFDIAG '
                            '(obstacle_velocity_normal_rot_max)'),
            DeclareLaunchArgument(
                'obstacle_identity_guard',
                default_value=str(_DEFAULTS.get(
                    'obstacle_identity_guard', 'false')),
                description='Discard a control point closing-speed state when '
                            'its nearest obstacle changes identity (different '
                            'track_id, or closest_point_human jumped further '
                            'than the fastest admitted obstacle could travel). '
                            'Stops the residual estimator differencing the '
                            'distance across two different bodies when one '
                            'static and one moving obstacle swap places; the '
                            'tracker estimate is unaffected. Watch nid= in '
                            'CBFDIAG (obstacle_velocity_identity_jump)'),
            DeclareLaunchArgument(
                'latency_compensation',
                default_value=str(_DEFAULTS.get('latency_compensation', 'false')),
                description='Move each tracked obstacle forward by the measured '
                            'blind time and tighten by the propagated position '
                            'uncertainty (cbf_safety_filter '
                            'enable_latency_compensation). OFF by default.'),
            DeclareLaunchArgument(
                'uncertainty_margin',
                default_value=str(_DEFAULTS.get('uncertainty_margin', 'false')),
                description='Tighten the barrier by the tracker own admitted '
                            'velocity uncertainty. Inert without a track'),
            DeclareLaunchArgument(
                'sim_obstacle',
                default_value=str(_DEFAULTS.get('sim_obstacle', 'false')),
                description='DANGER: render a synthetic sphere into the depth '
                            'stream so the whole avoidance chain can be '
                            'exercised end to end. The arm WILL move away from '
                            'something that is not there - never with a person '
                            'nearby'),
            DeclareLaunchArgument(
                'depth_bag',
                default_value=str(_DEFAULTS.get('depth_bag', '')),
                description='Path to a rosbag to replay as the DEPTH SOURCE '
                            'instead of a live camera (only the depth image and '
                            'camera_info are played, so TF and joint states '
                            'still come from the running robot). Empty = off'),
            DeclareLaunchArgument(
                'torque_command_topic',
                default_value=str(_DEFAULTS.get('torque_command_topic', 'torque_cmd')),
                description='Topic rt_torque_controller reads tau from (relative to '
                            'the controller_manager namespace)'),
            DeclareLaunchArgument(
                'controller_spawner_timeout_s',
                default_value=str(_DEFAULTS.get('controller_spawner_timeout_s', '30.0')),
                description='[s] controller_manager spawner timeout'),
            DeclareLaunchArgument(
                'torque_dynamics_delay_s',
                default_value=str(_DEFAULTS.get('torque_dynamics_delay_s', '2.0')),
                description='[s] delay before cbf_safety_filter + qddot_to_torque'),
            DeclareLaunchArgument(
                'torque_rtd_delay_s',
                default_value=str(_DEFAULTS.get('torque_rtd_delay_s', '2.0')),
                description='[s] delay before real_time_distance'),
            DeclareLaunchArgument(
                'torque_commander_extra_delay_s',
                default_value=str(_DEFAULTS.get('torque_commander_extra_delay_s', '2.0')),
                description='[s] added to control_spawner_delay_s before the commander'),
            DeclareLaunchArgument(
                'torque_world_tf_delay_s',
                default_value=str(_DEFAULTS.get('torque_world_tf_delay_s', '1.0')),
                description='[s] delay before the world -> base static TF'),
            DeclareLaunchArgument(
                'torque_camera_tf_delay_s',
                default_value=str(_DEFAULTS.get('torque_camera_tf_delay_s', '1.0')),
                description='[s] delay before the base -> camera_link static TF'),
            DeclareLaunchArgument(
                'torque_image_republisher_extra_delay_s',
                default_value=str(_DEFAULTS.get(
                    'torque_image_republisher_extra_delay_s', '3.0')),
                description='[s] added to camera_delay_s before the image republisher'),
            DeclareLaunchArgument(
                'torque_finger_pub_delay_s',
                default_value=str(_DEFAULTS.get('torque_finger_pub_delay_s', '2.0')),
                description='[s] delay before the MoveIt finger joint-state publisher'),
            DeclareLaunchArgument(
                'torque_finger_pub_rate_hz',
                default_value=str(_DEFAULTS.get('torque_finger_pub_rate_hz', '10.0')),
                description='[Hz] MoveIt finger joint-state publisher rate'),

            DeclareLaunchArgument(
                'start_rosbag',
                default_value=str(_DEFAULTS.get('start_rosbag', 'false')),
                description='Record a bag with every topic bag_replay.launch.py '
                            'and scripts/ball_throw_eval.py need (zstd)'),
            DeclareLaunchArgument(
                'rosbag_output_dir',
                default_value=str(_DEFAULTS.get('rosbag_output_dir', '')),
                description='Bag directory; empty = ~/ros2_bags/rosbag_<time>'),
            DeclareLaunchArgument(
                'rosbag_delay_s',
                default_value=str(_DEFAULTS.get('rosbag_delay_s', '3.0')),
                description='[s] after real_time_distance starts'),

            DeclareLaunchArgument(
                'rt_pin_cpu',
                default_value=str(_DEFAULTS.get('rt_pin_cpu', '3')),
                description="CPU for the ros2_control_node SCHED_FIFO thread; "
                            "must be one of the isolcpus cores. '' disables pinning"),

            OpaqueFunction(function=_launch_all),
        ]
    )
