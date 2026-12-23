"""Human-to-robot handover on the Franka FR3 (Franka Hand, D405 on the hand).

stack:=perception  D455 + D405 -> hand_tracker (with its Kalman, hand-state and distance/observer stages);
                   object_in_hand (YOLO object in hand, D405 + its D455 part), grasp pose node (grasp_method rl: the FR3 RL grasp),
                   obstacle_distance (obstacle distances for the gesture). No gripper_state: the Franka Hand reports its own state
                   (handover_manager, follow/franka_hand.py).
stack:=commander   handover_manager (state machine) -> /handover/tcp_target -> ruckig_follower -> joint ACCELERATIONS at 1 kHz on
                   /NS_1/qddot_nom. The driver starts separately via fr3_robot.launch.py without the CBF filter.
stack:=all         both. Lab launcher in scripts/franka_voice.sh and twin in tools/fr3_twin.
sim_clock:=true    every node on /clock (a bag played slower than real time)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node




def as_bool(value) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'y', 'on')
_QDDOT_NOM_TOPIC = '/qddot_nom'
_QDDOT_SAFE_TOPIC = '/qddot_safe'
PERCEPTION_ENV = {'OPENBLAS_NUM_THREADS': '1'}
if os.path.isdir('/ros2_ws/src/.fr3_assets/rtmlib/hub'):
    PERCEPTION_ENV['TORCH_HOME'] = '/ros2_ws/src/.fr3_assets/rtmlib'
SOLVER_ENV = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}


def _share():
    return get_package_share_directory('franka_thales_experiments')


def _scripts():
    """The scripts are installed with the package (setup.py data_files)."""
    return os.path.join(_share(), 'scripts')


def _realsense(serial, extra=None):
    # Included scoped: rs_launch.py sees only its own arguments.
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={'align_depth.enable': 'true', 'serial_no': serial, **(extra or {})}.items())], scoped=True, forwarding=False)


# grasp pose node per grasp_method: rl = the FR3 grasp node (rules + evaluator, grasp_fr3_finale.sh)
POSE_SCRIPTS = {'rl': 'grasp_pose_rl.py'}
# the reference configuration of the FR3 grasp (tools/fr3_twin/simula.py, measured 10-11/11 in the full simulation)
RL_POSE_ARGS = ['-p', 'propagate_s:=3.0', '-p', 'reject_s:=4.0', '-p', 'approach_thresh_deg:=85.0', '-p', 'cuda_graph:=true',
                '-p', 'fuse_s:=0.5', '-p', 'executor_overshoot_m:=0.0', '-p', 'gq5_trt:=none',
                '-p', 'gq5_dir:=/ros2_ws/src/franka_experiments/models/rl_grasp/gq5n2',
                '-p', 'cut_fallback_s:=1.0', '-p', 'rim_v2:=true', '-p', 'palm_top_deg:=20.0', '-p', 'rim_bonus:=0.3',
                '-p', 'wake_on_detection:=true']


def _pose_args(method):
    extra = os.environ.get('POSE_ARGS', '').split()  # e.g. POSE_ARGS="-p fuse_s:=0.3", lab trials with another setting
    return (RL_POSE_ARGS if method == 'rl' else []) + extra


def robot_mask_config(path):
    """fr3_complete.yaml with the D405 where its calibration says it is (utils/tool_geometry.d405_shapes): FR3_D405_EXTRINSICS, else
    d405_extrinsics.yaml beside it. 23/12/2026: always, also without the wrist camera's node (gesture, inspect), where the shape was the
    fixed one of September. The free cable is not in it."""
    import tempfile
    import yaml
    from franka_thales_experiments.utils.tool_geometry import d405_shapes
    real = os.path.join(os.path.dirname(path), 'd405_extrinsics.yaml')
    ext = os.environ.get('FR3_D405_EXTRINSICS') or real
    e, cfg = yaml.safe_load(open(ext)), yaml.safe_load(open(path))
    cfg['meshes']['tool_shapes'] = d405_shapes(e, taped='scotch' in os.path.basename(ext))
    with tempfile.NamedTemporaryFile('w', suffix='_fr3_complete.yaml', delete=False) as f:
        yaml.safe_dump(cfg, f, sort_keys=False)
    return f.name


def _launch_setup(context):
    arg = lambda k: LaunchConfiguration(k).perform(context)
    # 20/11: sim_clock:=true, every node on /clock (scripts/replay_slow.sh: a bag played slower than real time, its clock published)
    sim_time = arg('sim_clock') == 'true'
    # stack: 'commander' = ruckig_follower + handover_manager (the driver apart: torque_control_stack.launch.py motion_source:=none),
    # 'perception' = cameras, tracker, networks, grasp pose; 'all' = both. The torque / qddot / CBF pipeline is in
    # branch archive/cbf-torque.
    stack = arg('stack')
    robot, perception = stack in ('all', 'commander'), stack in ('all', 'perception')

    actions = []
    if robot:
        # behavior:=follow / grasp: handover_manager drives ruckig_follower (IK -> Ruckig -> joint accelerations at 1 kHz)
        actions.append(Node(package='franka_thales_experiments', executable='ruckig_follower', name='ruckig_follower', additional_env=SOLVER_ENV,
                            output='screen', parameters=[{'use_sim_time': sim_time, 'k_pos': 0.5}],
                            arguments=['--ros-args', *arg('follower_args').split()] if arg('follower_args').strip() else []))
        manager = {'use_sim_time': sim_time, 'grasp_enabled': arg('behavior') == 'grasp'}
        # The merged joint_states topic can repeat an old finger width if the gripper stops.
        # The twin and bag replay use their recorded combined joint stream.
        # 22/12: not over the one in exec_args (scripts/franka_voice.sh NOGRIPPER=1: the fake hand; this one won and the brain saw the
        # gripper closed, follow and grasp refused)
        if not sim_time and 'hand_joint_states_topic:=' not in arg('exec_args'):
            manager['hand_joint_states_topic'] = '/NS_1/franka_gripper/joint_states'
        actions.append(Node(package='franka_thales_experiments', executable='handover_manager', name='handover_manager', additional_env=SOLVER_ENV,
                            output='screen', parameters=[manager],
                            # 9/12: also BRAIN_ARGS from the environment (config/grasp_lab_9dic.sh: the new-offer rule), as in the twin
                            arguments=(['--ros-args', *arg('exec_args').split(), *os.environ.get('BRAIN_ARGS', '').split()]
                                       if (arg('exec_args').strip() or os.environ.get('BRAIN_ARGS', '').strip()) else [])))

    # the perception configs (camera_extrinsics.yaml, hand_tracking.yaml) are in 'base': the FR3 URDF's own root (base -> fr3_link0),
    # published by the driver's robot_state_publisher (the KUKA needed a base_link -> base here)

    if perception and as_bool(arg('cameras')):
        # d455_profile '' = the driver's default (1280x720x30); e.g. 848x480x60. d405_fps 30 / 60.
        p455 = arg('d455_profile').strip()
        # d455_temporal: the driver's edge-preserving temporal depth filter (depth noise 7.1 -> 4.8 mm, ~1.5 frames of lag).
        x455 = {'rgb_camera.color_profile': p455, 'depth_module.depth_profile': p455} if p455 else {}
        if as_bool(arg('d455_temporal')):
            x455['temporal_filter.enable'] = 'true'
        if arg('d455_color_config').strip():   # 1/12: the colour image levels (config/d455_color.yaml), no recalibration
            x455['config_file'] = arg('d455_color_config').strip()
        actions.append(_realsense(arg('camera_serial'), x455 or None))
        if as_bool(arg('d405')):   # 21/12: d405:=false = no wrist camera (the FR3 without its hand, scripts/franka_voice.sh NOGRIPPER=1)
          actions.append(_realsense(arg('d405_serial'), {
            'camera_namespace': 'd405', 'camera_name': 'd405', 'enable_infra1': 'false', 'enable_infra2': 'false',
            # 27/11: no hardware reset at start (it left the D405 busy, get_xu): the camera watchdog restarts / resets it if needed
            'initial_reset': 'false',
            # 17/11: d405_res 480x270 when the D405 is on USB 2 (lab scripts choose it): 640x480 does not fit there at 30 Hz
            'depth_module.color_profile': f"{arg('d405_res')}x{arg('d405_fps')}", 'depth_module.depth_profile': f"{arg('d405_res')}x{arg('d405_fps')}",
            # Manual D405 exposure [us] (0 = auto, which burnt most of the frame): 5000 us at gain 16, 1.7 % saturated.
            **({'depth_module.enable_auto_exposure': 'false', 'depth_module.exposure': arg('d405_exposure'),
                'depth_module.gain': arg('d405_gain')}
               if int(arg('d405_exposure')) > 0 else {})}))

    hand_tracking_yaml = os.path.join(_share(), 'config', 'hand_tracking.yaml')

    def pipeline_node(executable, overrides=None, use_yaml=True, **kwargs):
        return Node(package='franka_thales_experiments', executable=executable, output='screen',
                    additional_env=PERCEPTION_ENV,
                    parameters=(([hand_tracking_yaml] if use_yaml else [])
                                + [{'use_sim_time': sim_time, **(overrides or {})}]), **kwargs)

    # object_in_hand: its own process (27/11 on the KUKA: two networks in one Python process slowed each other down 5-10x).
    # 28/11: d455_object is a part of object_in_hand (nodes/d455_object.py, D455Part): its parameters there as d455.<name>, its
    # network in object_in_hand's worker after each of its frames (one inference thread); start_d455_object:=false leaves it out
    # 23/12: d455_process:=true (franka_voice.sh): the part in a process of its own, as on the final KUKA, on every D455 frame
    d455_apart = as_bool(arg('d455_process')) and as_bool(arg('start_d455_object')) and as_bool(arg('start_grasp'))
    d455 = {'d455_part': as_bool(arg('start_d455_object')) and not d455_apart, 'd455.zoom': float(arg('d455_zoom')), 'd455.zoom2': float(arg('d455_zoom2')),
            'd455.obj_score': float(arg('d455_obj_score')), **({'d455.d405_skip_s': 0.0} if as_bool(arg('both_cameras')) else {})}
    sections = {
        'object_in_hand': {'yolo_tensorrt': True, 'both_cameras': as_bool(arg('both_cameras')),
                           'publish_fingers': False,   # the Franka Hand reports its fingers itself (follow/franka_hand.py)
                           'replay_arm_gate': arg('replay_arm_gate') == 'true', **d455}}
    wanted = [n for n, on in (('object_in_hand', as_bool(arg('start_grasp'))),) if on]
    import tempfile
    import yaml
    pfile = tempfile.NamedTemporaryFile('w', suffix='_perception_params.yaml', delete=False)
    yaml.safe_dump({n: {'ros__parameters': {'use_sim_time': sim_time, **sections[n]}} for n in wanted}, pfile)
    pfile.close()
    perception_nodes = [Node(package='franka_thales_experiments', executable=n, name=n, output='screen', additional_env=PERCEPTION_ENV,
                             parameters=[pfile.name]) for n in wanted]
    if d455_apart:   # python3 -m: no new executable to build
        perception_nodes.append(ExecuteProcess(
            cmd=['python3', '-m', 'franka_thales_experiments.nodes.d455_object', '--ros-args', '-p', f'use_sim_time:={str(sim_time).lower()}',
                 '-p', f"d455.zoom:={d455['d455.zoom']}", '-p', f"d455.zoom2:={d455['d455.zoom2']}", '-p', f"d455.obj_score:={d455['d455.obj_score']}",
                 '-p', 'd455.d405_skip_s:=0.0', '-p', 'd455.rate_hz:=120.0'],   # over the camera's 60: every frame
            name='d455_object', output='screen', additional_env=PERCEPTION_ENV))

    actions.append(TimerAction(period=2.0, condition=IfCondition(str(perception).lower()), actions=[
        # 14/11: start_tracker:=false (scripts/decision_replay.sh): the hand state is replayed from a run bag (no D455 depth in it)
        pipeline_node('hand_tracker', {'hand_detector': arg('hand_detector'), 'rtmw_mode': arg('rtmw_mode'),
                                             'gripper_camera': as_bool(arg('gripper_camera')),
                                             'gesture_hand_model': as_bool(arg('gesture_hand_model'))},
                      condition=IfCondition(LaunchConfiguration('start_tracker'))),
        # 28/11: hand_distance is a stage of hand_tracker (its frame thread); alone only when the tracker does not run (replays of
        # bags without the D455 depth: the recorded hand state)
        pipeline_node('hand_distance', name='hand_distance', condition=UnlessCondition(LaunchConfiguration('start_tracker'))),
        # obstacle_distance: the arm's obstacle distances for the gesture's anti-collision.
        pipeline_node('obstacle_distance', {
            'robot_config_path': robot_mask_config(os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'fr3_complete.yaml')),
            'camera_extrinsics_path': os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'camera_extrinsics.yaml'),
            # Its overlay on /obstacle_distance/overlay_image (scripts/lab_views.py).
            'publish_overlay_image': as_bool(arg('rt_distance_overlay'))},
            use_yaml=False, condition=IfCondition(LaunchConfiguration('start_rt_distance'))),
        # 19/11: both_cameras (lab_voice.sh BOTH_CAMS=1): the D405 detection on every D405 frame and d455_object never paused (grasp.py)
        # d455_object: the object in the hand from the fixed D455 where the D405 does not see the hand; d455_zoom 1.5 at 848x480.
        ExecuteProcess(cmd=['python3', os.path.join(_scripts(), POSE_SCRIPTS[arg('grasp_method')]), 'pose',
                            '--ros-args', '-p', f'use_sim_time:={str(sim_time).lower()}'] + _pose_args(arg('grasp_method')),
                       output='screen', additional_env=PERCEPTION_ENV,
                       condition=IfCondition(LaunchConfiguration('start_grasp_pose'))),
        *perception_nodes,
    ]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stack', default_value='all',
                              description="all | perception (cameras, tracker, networks, grasp pose) | "
                                          "commander (brain + follower; the driver apart: torque_control_stack.launch.py motion_source:=none)"),
        DeclareLaunchArgument('exec_args', default_value='', description='extra --ros-args for the commander/executor'),
        DeclareLaunchArgument('follower_args', default_value='', description='extra --ros-args for the joint follower, e.g. "-p tracker:=position"'),
        DeclareLaunchArgument('behavior', default_value='executor',
                              description="control:=ruckig: executor (older grasp cycle) | follow (handover_manager, "
                                          "following up to the pregrasp) | grasp (handover_manager with the grasp cycle)"),
        DeclareLaunchArgument('cameras', default_value='true', description='start the D455 and the D405 drivers'),
        DeclareLaunchArgument('start_rt_distance', default_value='true', description='obstacle_distance (obstacle distances of the arm, gesture anti-collision)'),
        DeclareLaunchArgument('rt_distance_overlay', default_value='false', description='obstacle_distance publishes its overlay image (lab_views.py shows it)'),
        DeclareLaunchArgument('start_tracker', default_value='true', description='hand tracker + Kalman + hand state (false: replayed from a bag)'),
        DeclareLaunchArgument('d455_temporal', default_value='false', description='24/11: the D455 driver temporal depth filter'),
        DeclareLaunchArgument('d455_color_config', default_value=os.path.join(get_package_share_directory('franka_thales_experiments'), 'config', 'd455_color.yaml'),
                              description="D455 colour options (brightness), '' = the driver's defaults"),
        DeclareLaunchArgument('camera_serial', default_value='_318122300288', description='D455 (main camera; FR3 lab, 22/12/2026: was the KUKA one)'),
        DeclareLaunchArgument('d405', default_value='true', description='21/12: start the D405 driver (false: no wrist camera)'),
        DeclareLaunchArgument('d405_serial', default_value='_126122270738', description='D405 (wrist camera; FR3 lab)'),
        DeclareLaunchArgument('d405_exposure', default_value='5000', description='D405 manual exposure [us], 0 = auto'),
        DeclareLaunchArgument('d455_profile', default_value='', description="D455 colour + depth profile, e.g. 848x480x60; '' = driver default (1280x720x30)"),
        DeclareLaunchArgument('d405_res', default_value='640x480', description='D405 colour + depth resolution (480x270 on USB 2)'),
        DeclareLaunchArgument('d405_fps', default_value='30', description='D405 colour + depth fps at 640x480 (30, 60; 60 needs USB 3)'),
        DeclareLaunchArgument('d405_gain', default_value='16', description='D405 gain with the manual exposure'),
        DeclareLaunchArgument('hand_detector', default_value='rtmw'),
        DeclareLaunchArgument('rtmw_mode', default_value='lightweight'),
        DeclareLaunchArgument('gesture_hand_model', default_value='true',
                              description='17/11: the hand model for the gestures too (false: RTMW keypoints, the tracker faster)'),
        DeclareLaunchArgument('gripper_camera', default_value='true',
                              description='use the D405 for the hand close to the gripper'),
        DeclareLaunchArgument('start_grasp', default_value='false', description='object_in_hand: the object held in the hand (YOLO)'),
        DeclareLaunchArgument('start_grasp_pose', default_value='false', description='grasp pose node'),
        DeclareLaunchArgument('grasp_method', default_value='rl',
                              description='grasp pose node: rl (the only one)'),
        DeclareLaunchArgument('start_d455_object', default_value='true'),
        DeclareLaunchArgument('d455_process', default_value='false', description='23/12: the D455 object detector in a process of its own, on every frame (as the final KUKA)'),
        DeclareLaunchArgument('replay_arm_gate', default_value='false', description='20/11: bag replays: D405 frames only where the simulated arm is where the recorded one was'),
        DeclareLaunchArgument('sim_clock', default_value='false', description='20/11: true: every node on use_sim_time (/clock from a bag player, scripts/replay_slow.sh)'),
        DeclareLaunchArgument('both_cameras', default_value='false', description='19/11: the networks always on both cameras (grasp both_cameras, d455_object never paused)'),
        DeclareLaunchArgument('d455_zoom', default_value='2.0', description='d455_object crop zoom (17/11 twin: 1.5 better at 848x480)'),
        # 18/11: a second, closer crop of the hand (e.g. 4.0) and the object score (0.35): small / occluding objects (d455_object.py)
        DeclareLaunchArgument('d455_zoom2', default_value='0.0', description='second D455 crop zoom, 0 off'),
        DeclareLaunchArgument('d455_obj_score', default_value='0.5', description='D455 held-object score threshold'),
        OpaqueFunction(function=_launch_setup),
    ])
