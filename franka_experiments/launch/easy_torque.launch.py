"""Easy torque — pick & place on the rt_torque_controller pipeline.

Pipeline (identical in both modes):
  pick_place_qddot_commander → /NS_1/qddot_nom → qddot_to_torque → /NS_1/torque_cmd
  → rt_torque_controller → hardware (real FR3) | Gazebo (simulation)

control_mode:=cbf inserts the acceleration-level CBF between the two:
  /NS_1/qddot_nom → cbf_safety_filter → /NS_1/qddot_safe → qddot_to_torque
  and rt_torque_controller integrates /NS_1/qddot_safe (the same q̈ that becomes τ_ff).

On the real robot control_mode:=cbf also starts real_time_distance (depth obstacles,
/cbf/per_link_distances). human:=true adds the human-arm perception (tracker, distance,
visualizer, logger); human_distance publishes /human/per_link_distances, which the
filter merges with the depth obstacles.

real:=true  (default)  franka bringup (driver + broadcasters) + RT pinning + RViz
                       (+ RealSense driver with control_mode:=cbf or human:=true)
real:=false            Gazebo + robot_state_publisher + joint_state_publisher +
                       clock bridge + RViz, all under the same namespace as the
                       real robot so every node sees the same topics
                       (gui:=false: Gazebo server only, no RViz).
                       (+ with human:=true, camera topics of human_bag replayed on
                        Gazebo's clock; default /bags/cbf_final, human_bag:='' = none)
real:=false simulator:=python
                       the FR3 twin instead of Gazebo (franka_experiments/twin):
                       torque_simulator is the robot plus rt_torque_controller in
                       Python at 1 kHz (libfranka's limitRate and one-cycle delay,
                       the motors' inertia, joint noise, the joint_velocity_violation
                       reflex), with the real robot's controller gains; wall clock.
                       human_source:=synthetic: synthetic_human instead of the tracker.

Examples
    ros2 launch franka_experiments easy_torque.launch.py              # real robot
    ros2 launch franka_experiments easy_torque.launch.py real:=false  # Gazebo
    ros2 launch franka_experiments easy_torque.launch.py control_mode:=cbf human:=true
    ros2 launch franka_experiments easy_torque.launch.py real:=false \\
        control_mode:=cbf human:=true human_bag:=/bags/varied
    ros2 launch franka_experiments easy_torque.launch.py real:=false simulator:=python \\
        commander:=mpc control_mode:=cbf human:=true human_source:=synthetic

commander:=mpc replaces the pick & place controller with mpc_commander: the pick & place
node keeps running as the task only (reference_only: publishes /task/trajectory, no q̈)
and the MPC publishes /NS_1/qddot_nom. With control_mode:=cbf the CBF filters it
(shielded MPC) with config/cbf_shield.yaml on top of fr3_control.yaml: the barriers only,
reactive (the forecast lives in the MPC), without the layers that shape the motion of the
CBF alone. mpc_human_mode:=static freezes the arm in the MPC's rows (ablation;
scripts/mpc_prediction_ablation.sh, scripts/mpc_human_replay.py).
The MPC builds its QP at 50 Hz in a child process and re-solves it at 250 Hz (defaults of
mpc_fast_hz / mpc_build_hz / mpc_build_process; '' = mpc.yaml: one solve per 50 ms build).
mpc_profile:=kuka loads config/mpc_kuka.yaml on top of mpc.yaml: the rest of the MPC settings
tested on the KUKA (slew, trust region, early push, 1 s lookahead, ...).
Logs go to experiment_logs/<nominal|cbf|mpc|mpc_cbf>/<run_name>.
"""

import os
import time
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from franka_experiments.utils.config import (
    load_franka_config_defaults,
    load_launch_defaults,
)
from franka_experiments.utils.distance_utils import load_robot_config
from franka_experiments.utils.launch_support import (
    declare_robot_args,
    declare_rt_torque_args,
    pick_controllers_yaml,
    resolve_controller_manager_name,
    rviz_config_for_namespace,
)

_LAUNCH_DEFAULTS, _ = load_launch_defaults()
_BRINGUP_DEFAULTS, _ = load_franka_config_defaults()
_DEFAULTS = {**_LAUNCH_DEFAULTS, **_BRINGUP_DEFAULTS}
_DEFAULTS['load_gripper'] = 'true'
_QDDOT_NOM_TOPIC = '/NS_1/qddot_nom'
_QDDOT_SAFE_TOPIC = '/NS_1/qddot_safe'
_FAST_JOINT_STATES = '/NS_1/franka/joint_states'
_CONTROL_MODES = ('nominal', 'cbf')
_SIMULATORS = ('gazebo', 'python')
_HUMAN_SOURCES = ('', 'synthetic')
_COMMANDERS = ('pick_place', 'mpc')

# human_distance's output, merged by cbf_safety_filter with real_time_distance's
_HUMAN_PER_LINK_TOPIC = '/human/per_link_distances'

# Camera topics of a recorded bag; its robot topics (/NS_1/joint_states, /tf) would
# fight with the simulated robot, so only these are replayed
_CAMERA_TOPICS = [
    '/camera/camera/color/image_raw',
    '/camera/camera/color/camera_info',
    '/camera/camera/aligned_depth_to_color/image_raw',
    '/camera/camera/aligned_depth_to_color/camera_info',
]

# One BLAS thread per numpy node, as in torque_control_stack.launch.py
_SINGLE_THREAD_BLAS = {
    'OPENBLAS_NUM_THREADS': '1',
    'OMP_NUM_THREADS': '1',
    'MKL_NUM_THREADS': '1',
    'NUMEXPR_NUM_THREADS': '1',
}

# Kd di rt_torque_controller in Gazebo
_SIM_D_GAINS = [30.0, 30.0, 30.0, 25.0, 10.0, 10.0, 1.0]

def _as_bool(value) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes', 'y', 'on')


def _gazebo_robot_description(p, controllers_yaml):
    """URDF for Gazebo with the ros2_control plugin retargeted at this stack.
    The plugin is configured with the same controllers.yaml as the real robot,
    so the rt_torque_controller sees the same parameters (Kd, LPF, etc.)
    """
    xacro_file = os.path.join(
        get_package_share_directory('franka_description'),
        'robots', p['arm_id'], f"{p['arm_id']}.urdf.xacro",
    )
    doc = xacro.process_file(
        xacro_file,
        mappings={
            'arm_id': p['arm_id'],
            'hand': 'true',
            'ee_id': 'franka_hand',
            'ros2_control': 'true',
            'gazebo': 'true',
            'gazebo_effort': 'true',   # expose the effort command interface
        },
    )
    for joint in doc.getElementsByTagName('joint'):
        if joint.getAttribute('type') != 'prismatic':
            continue
        if not joint.getAttribute('name').startswith(f"{p['arm_id']}_finger_joint"):
            continue
        joint.setAttribute('type', 'fixed')
        for mimic in joint.getElementsByTagName('mimic'):
            joint.removeChild(mimic)
    for plugin in doc.getElementsByTagName('plugin'):
        if plugin.getAttribute('filename') != 'franka_ign_ros2_control-system':
            continue
        for params in plugin.getElementsByTagName('parameters'):
            params.firstChild.data = controllers_yaml
        ros = doc.createElement('ros')
        if p['namespace']:
            ns = doc.createElement('namespace')
            ns.appendChild(doc.createTextNode('/' + p['namespace'].strip('/')))
            ros.appendChild(ns)
        remap = doc.createElement('remapping')
        remap.appendChild(doc.createTextNode('joint_states:=franka/joint_states'))
        ros.appendChild(remap)
        plugin.appendChild(ros)
    return doc.toxml()


def _real_robot_actions(p, controllers_yaml, cm_name, use_fake):
    actions = []

    # ── Franka Bringup (Driver + state broadcaster) ─────────────────────────
    franka_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('franka_bringup'), 'launch', 'franka.launch.py',
        )),
        launch_arguments={
            'arm_id': p['arm_id'],
            'robot_ip': p['robot_ip'],
            'namespace': p['namespace'],
            'use_fake_hardware': p['use_fake_hardware'],
            'fake_sensor_commands': p['fake_sensor_commands'],
            'load_gripper': p['load_gripper'],
            'controllers_yaml': controllers_yaml,
        }.items(),
    )
    actions.append(franka_launch)

    # ── Torque Controller Spawner ───────────────────────────────────────────
    controller_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['rt_torque_controller', '--controller-manager', cm_name],
        output='screen',
    )
    actions.append(TimerAction(period=2.0, actions=[controller_spawner]))

    # ── Pin del thread RT sul core isolato ─────────────────────────────────
    # Stesso meccanismo di torque_control_stack.launch.py (vedi
    # tools/rt-tuning/README.md): senza pin il thread SCHED_FIFO di
    # ros2_control_node può migrare su un core con IRQ (wifi/nvme) che lo
    # stallano per millisecondi → FCI deadline mancate →
    # communication_constraints_violation. Parte insieme allo spawner: lo
    # script aspetta da sé che il thread FF compaia. rt_pin_cpu:='' disattiva.
    rt_pin_cpu = str(p['rt_pin_cpu']).strip()
    if rt_pin_cpu and not use_fake:
        pin_rt_thread = ExecuteProcess(
            cmd=['bash', os.path.join(
                get_package_share_directory('franka_experiments'),
                'scripts', 'pin_rt_thread.sh',
            ), rt_pin_cpu, '60'],
            output='screen',
        )
        actions.append(TimerAction(period=2.0, actions=[pin_rt_thread]))

    actions.append(TimerAction(period=2.5, actions=_filter_and_dynamics_nodes(p, False)))
    actions.append(TimerAction(period=3.0, actions=[_rviz_node(p, False)]))
    actions.append(TimerAction(period=4.0, actions=_commander_nodes(p, False)))

    if _cbf_enabled(p) or _as_bool(p['human']):
        # RealSense driver with depth aligned to color, as human.launch.py
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py',
            )),
            # publish_tf off: the driver's camera_color_frame -> camera_color_optical_frame
            launch_arguments={'align_depth.enable': 'true', 'publish_tf': 'false'}.items(),
        ))
    if _cbf_enabled(p):
        actions.append(TimerAction(period=2.5, actions=[_real_time_distance_node()]))
    if _as_bool(p['human']):
        actions.extend(_human_nodes(p, False))
    actions += [_logger_node(p, False), _visualizer_node(False)]
    return actions


def _simulation_actions(p, controllers_yaml, cm_name):
    actions = []
    ns = p['namespace']

    # ── Gazebo (GUI + physics; gui:=false = the server only) ─────────────────
    actions.append(SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(get_package_share_directory('franka_description')),
    ))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py',
        )),
        launch_arguments={'gz_args': 'empty.sdf -r' + ('' if _as_bool(p['gui']) else ' -s')}.items(),
    ))
    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    ))

    # ── Robot description / TF ──────────────────────────────────────────────
    # Same layout as franka.launch.py: JSB → franka/joint_states (1 kHz) →
    # joint_state_publisher → joint_states (30 Hz) → robot_state_publisher.
    actions.append(Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        namespace=ns,
        parameters=[{
            'robot_description': _gazebo_robot_description(p, controllers_yaml),
            'use_sim_time': True,
        }],
        output='screen',
    ))
    actions.append(Node(
        package='joint_state_publisher', executable='joint_state_publisher',
        name='joint_state_publisher', namespace=ns,
        parameters=[{
            'source_list': ['franka/joint_states'],
            'rate': 30,
            'use_robot_description': False,
            'use_sim_time': True,
        }],
        output='screen',
    ))

    # ── Spawn in Gazebo → JSB → rt_torque_controller → commander ───────────
    # Chained on process exit rather than on timers: how long Gazebo takes to
    # come up varies a lot, and a spawner that starts before the in-process
    # controller_manager exists just times out.
    robot_description_topic = ('/' + ns.strip('/') if ns else '') + '/robot_description'
    spawn_entity = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', robot_description_topic, '-name', p['arm_id']],
        output='screen',
    )
    jsb_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', cm_name,
                   '--controller-manager-timeout', '30'],
        output='screen',
    )
    torque_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['rt_torque_controller', '--controller-manager', cm_name,
                   '--controller-manager-timeout', '30'],
        output='screen',
    )
    actions.append(TimerAction(period=2.0, actions=[spawn_entity]))
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=spawn_entity, on_exit=[jsb_spawner])))
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=jsb_spawner,
        on_exit=[torque_spawner, *_filter_and_dynamics_nodes(p, True)])))
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=torque_spawner,
        on_exit=[TimerAction(period=2.0, actions=_commander_nodes(p, True))])))

    if _as_bool(p['gui']):
        actions.append(TimerAction(period=3.0, actions=[_rviz_node(p, True)]))

    actions += [_logger_node(p, True), _visualizer_node(True)]
    if _as_bool(p['human']):
        actions.extend(_human_nodes(p, True))
        if p['human_bag']:
            # Camera topics only and NO --clock: Gazebo owns /clock. The image stamps stay
            # those of the recording; the tracker only uses their differences, and
            # cbf_safety_filter falls back to the receipt time for an implausible capture age.
            actions.append(TimerAction(period=5.0, actions=[ExecuteProcess(
                cmd=['ros2', 'bag', 'play', os.path.expanduser(p['human_bag']), '--loop',
                     '--read-ahead-queue-size', '1000', '--topics', *_CAMERA_TOPICS],
                output='screen',
            )]))
    return actions


def _twin_robot_description(p):
    """URDF of the FR3 with its hand for robot_state_publisher, the fingers fixed as in Gazebo
    (the twin publishes the 7 arm joints only)."""
    xacro_file = os.path.join(
        get_package_share_directory('franka_description'),
        'robots', p['arm_id'], f"{p['arm_id']}.urdf.xacro",
    )
    doc = xacro.process_file(xacro_file, mappings={
        'arm_id': p['arm_id'], 'hand': 'true', 'ee_id': 'franka_hand'})
    for joint in doc.getElementsByTagName('joint'):
        if (joint.getAttribute('type') == 'prismatic'
                and joint.getAttribute('name').startswith(f"{p['arm_id']}_finger_joint")):
            joint.setAttribute('type', 'fixed')
            for mimic in joint.getElementsByTagName('mimic'):
                joint.removeChild(mimic)
    return doc.toxml()


def _python_twin_actions(p, controllers_yaml):
    """simulator:=python: the FR3 twin (twin/torque_simulator.py) in place of Gazebo + rt_torque_controller.

    torque_simulator is called rt_torque_controller and reads the controllers YAML generated for the real
    robot, so it has the real controller's gains, timeouts and envelope. Same topics as the real robot:
    franka/joint_states from the twin, joint_states (30 Hz) for robot_state_publisher. Wall clock."""
    ns = p['namespace']
    actions = [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher', namespace=ns,
            parameters=[{'robot_description': _twin_robot_description(p)}],
            output='log',
        ),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            name='joint_state_publisher', namespace=ns,
            parameters=[{'source_list': ['franka/joint_states'], 'rate': 30,
                         'use_robot_description': False}],
            output='log',
        ),
        Node(
            package='franka_experiments', executable='torque_simulator', name='rt_torque_controller',
            namespace=ns, output='screen', additional_env=_SINGLE_THREAD_BLAS,
            parameters=[controllers_yaml] + ([os.path.expanduser(p['twin_params'])] if p['twin_params'] else []),
        ),
        TimerAction(period=1.0, actions=_filter_and_dynamics_nodes(p, False)),
        TimerAction(period=3.0, actions=_commander_nodes(p, False)),
        _logger_node(p, False),
        _visualizer_node(False),
    ]
    if _as_bool(p['gui']):
        actions.append(TimerAction(period=1.0, actions=[_rviz_node(p, False)]))
    if _as_bool(p['human']):
        if p['human_source'] == 'synthetic':
            actions += [
                LogInfo(msg=f'[easy_torque] synthetic person → human_distance → {_HUMAN_PER_LINK_TOPIC}'),
                Node(package='franka_experiments', executable='synthetic_human', name='synthetic_human',
                     output='screen'),
                Node(package='franka_experiments', executable='human_distance', name='human_distance',
                     output='screen', additional_env=_SINGLE_THREAD_BLAS,
                     parameters=[{'joint_state_topic': _FAST_JOINT_STATES}]),
            ]
        else:
            actions.extend(_human_nodes(p, False))
            if p['human_bag']:
                # Camera topics only, on the wall clock like the twin
                actions.append(TimerAction(period=3.0, actions=[ExecuteProcess(
                    cmd=['ros2', 'bag', 'play', os.path.expanduser(p['human_bag']), '--loop',
                         '--read-ahead-queue-size', '1000', '--topics', *_CAMERA_TOPICS],
                    output='screen',
                )]))
    return actions


def _cbf_enabled(p) -> bool:
    return p['control_mode'] == 'cbf'


def _filter_and_dynamics_nodes(p, use_sim_time):
    """qddot_to_torque, preceded by cbf_safety_filter when control_mode:=cbf."""
    # ── Convertitore Dinamico (qddot_to_torque) ──────────────────────────────
    # Fondamentale: Converte le accelerazioni (q̈) in coppie (τ) usando Pinocchio.
    # Its input is /NS_1/qddot_safe: the CBF output, or the nominal q̈ remapped onto it.
    nodes = [Node(
        package='franka_experiments',
        executable='qddot_to_torque',
        name='qddot_to_torque',
        output='screen',
        additional_env=_SINGLE_THREAD_BLAS,
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[] if _cbf_enabled(p) else [(_QDDOT_SAFE_TOPIC, _QDDOT_NOM_TOPIC)],
    )]
    if _cbf_enabled(p):
        # ── CBF safety filter: /NS_1/qddot_nom → /NS_1/qddot_safe ───────────
        # Parameters not set here come from fr3_control.yaml. 'tracker' reads the
        # obstacle velocity human_distance computes from the Kalman filter (the
        # filter takes max(tracker, residual), so it is never less cautious than
        # 'residual'); vobs_in_hdot puts its signed component along the normal into ḣ.
        # human_prediction(_s) / human_k*_cbf act on the human rows only ('' = the yaml).
        # Behind the MPC, cbf_shield.yaml first: the shield profile (the arguments still win).
        shield = [os.path.join(get_package_share_directory('franka_experiments'), 'config',
                               'cbf_shield.yaml')] if p['commander'] == 'mpc' else []
        nodes.append(Node(
            package='franka_experiments',
            executable='cbf_safety_filter',
            name='cbf_safety_filter',
            output='both',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=shield + [{
                'use_sim_time': use_sim_time,
                'obstacle_velocity_source': p['obstacle_velocity_source'],
                'enable_vobs_in_hdot': _as_bool(p['vobs_in_hdot']),
                **({'enable_human_prediction': _as_bool(p['human_prediction'])}
                   if p['human_prediction'] else {}),
                **{name: float(p[arg]) for arg, name in (
                    ('human_prediction_s', 'human_prediction_horizon_s'),
                    ('human_k0_cbf', 'extra_k0_cbf'), ('human_k1_cbf', 'extra_k1_cbf')) if p[arg]},
                'extra_distance_topics': [_HUMAN_PER_LINK_TOPIC if _as_bool(p['human']) else ''],
            }],
        ))
    return nodes


def _real_time_distance_node():
    """Depth-image obstacles (table, objects, people) → /cbf/per_link_distances."""
    pkg_share = get_package_share_directory('franka_experiments')
    return Node(
        package='franka_experiments',
        executable='real_time_distance',
        name='real_time_distance',
        output='log',
        additional_env=_SINGLE_THREAD_BLAS,
        parameters=[{
            'robot_config_path': os.path.join(pkg_share, 'config', 'fr3_complete.yaml'),
            'camera_extrinsics_path': os.path.join(pkg_share, 'config', 'camera_extrinsics.yaml'),
        }],
    )


def _human_nodes(p, use_sim_time):
    """Human-arm perception feeding the CBF (same nodes as human.launch.py)."""
    pkg_share = get_package_share_directory('franka_experiments')
    extrinsics = load_robot_config(os.path.join(pkg_share, 'config', 'camera_extrinsics.yaml'))
    tr, rot = extrinsics['translation'], extrinsics['rotation']
    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fr3_to_camera_link',
        arguments=[
            '--x', str(tr['x']), '--y', str(tr['y']), '--z', str(tr['z']),
            '--qx', str(rot['x']), '--qy', str(rot['y']), '--qz', str(rot['z']), '--qw', str(rot['w']),
            '--frame-id', 'fr3_link0', '--child-frame-id', 'camera_color_optical_frame',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='log',
    )

    def human_node(executable, name, extra_params=None):
        return Node(
            package='franka_experiments',
            executable=executable,
            name=name,
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            parameters=[{'use_sim_time': use_sim_time, **(extra_params or {})}],
        )

    return [
        LogInfo(msg=f'[easy_torque] human perception: tracker, distance → {_HUMAN_PER_LINK_TOPIC}'),
        camera_tf,
        # pose_model: rtmw (GPU, index on the fingertip) | mediapipe; '' = human_params.yaml (rtmw)
        human_node('human_tracker', 'human_tracker',
                   {'pose_model': p['human_pose_model']} if p['human_pose_model'] else None),
        human_node('human_distance', 'human_distance', {'joint_state_topic': _FAST_JOINT_STATES}),
    ]


def _visualizer_node(use_sim_time):
    """RViz markers (/human_robot/markers) of every run: the TCP task preview, the MPC plan and
    the TCP trail, plus the arm, its forecast and the distances when human:=true."""
    return Node(
        package='franka_experiments',
        executable='human_visualizer',
        name='human_visualizer',
        output='screen',
        additional_env=_SINGLE_THREAD_BLAS,
        parameters=[{'use_sim_time': use_sim_time}],
    )


def _logger_node(p, use_sim_time):
    """CSV logs of every run: experiment_logs/<control_mode>/<run_name>, human CSVs with human:=true."""
    return Node(
        package='franka_experiments',
        executable='human_logging',
        name='human_logger',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'run_name': p['run_name'],
            'controller': _controller_name(p),
            'log_human': _as_bool(p['human']),
            'robot_state_topic': _FAST_JOINT_STATES,
        }],
    )


def _commander_nodes(p, use_sim_time):
    """The pick & place commander and, with commander:=mpc, mpc_commander tracking its preview."""
    mpc = p['commander'] == 'mpc'
    nodes = [Node(
        package='franka_experiments',
        executable='pick_place_qddot_commander',
        name='pick_place_qddot_commander',
        namespace=p['namespace'],
        output='screen',
        additional_env=_SINGLE_THREAD_BLAS,
        # With the MPC it is only the task: preview, phase, clock, no q̈
        parameters=[{'use_sim_time': use_sim_time, 'reference_only': mpc,
                     **({'resume_at_checkpoint': _as_bool(p['resume_at_checkpoint'])}
                        if p['resume_at_checkpoint'] else {}),
                     **({'clock_enabled': _as_bool(p['task_clock'])} if p['task_clock'] else {}),
                     **({'z_offset': float(p['task_z_offset'])} if p['task_z_offset'] else {})}],
    )]
    if mpc:
        nodes.append(Node(
            package='franka_experiments',
            executable='mpc_commander',
            name='mpc_commander',
            namespace=p['namespace'],
            output='screen',
            additional_env=_SINGLE_THREAD_BLAS,
            # config/mpc_<profile>.yaml on top of mpc.yaml (kuka: the KUKA's tested settings), the arguments last
            parameters=_mpc_profile_files(p) + [{'use_sim_time': use_sim_time,
                         **({'human_mode': p['mpc_human_mode']} if p['mpc_human_mode'] else {}),
                         **({'margin_mode': p['mpc_margin_mode']} if p['mpc_margin_mode'] else {}),
                         **({'n_branches': int(p['mpc_branches'])} if p['mpc_branches'] else {}),
                         **({'branch_step': int(p['mpc_branch_step'])} if p['mpc_branch_step'] else {}),
                         **({'forecast_model': p['mpc_forecast_model']} if p['mpc_forecast_model'] else {}),
                         **({'transit_scale': float(p['mpc_transit_scale'])} if p['mpc_transit_scale'] else {}),
                         **({'fast_rate_hz': float(p['mpc_fast_hz'])} if p['mpc_fast_hz'] else {}),
                         **({'build_rate_hz': float(p['mpc_build_hz'])} if p['mpc_build_hz'] else {}),
                         # the build process needs the re-solve (it publishes); old timing: mpc_fast_hz:=0 mpc_build_hz:=0
                         **({'build_process': _as_bool(p['mpc_build_process']) and p['mpc_fast_hz'] not in ('0', '0.0')}
                            if p['mpc_build_process'] else {}),
                         **({'cpus': p['mpc_cpus']} if p['mpc_cpus'] else {}),
                         **({'nice': int(p['mpc_nice'])} if p['mpc_nice'] else {}),
                         **({'rt_priority': int(p['mpc_rt'])} if p['mpc_rt'] else {})}],
        ))
    return nodes


def _mpc_profile_files(p):
    """[config/mpc_<mpc_profile>.yaml], or [] for mpc_profile:=full (mpc.yaml alone)."""
    if p['mpc_profile'] == 'full':
        return []
    path = os.path.join(get_package_share_directory('franka_experiments'), 'config', f"mpc_{p['mpc_profile']}.yaml")
    if not os.path.isfile(path):
        raise RuntimeError(f"mpc_profile '{p['mpc_profile']}': no config/mpc_{p['mpc_profile']}.yaml (full = none)")
    return [path]


def _controller_name(p) -> str:
    """What drives the robot, as human_logging names its folders."""
    if p['commander'] == 'mpc':
        return 'mpc_cbf' if _cbf_enabled(p) else 'mpc'
    return p['control_mode']


def _rviz_node(p, use_sim_time):
    # trajectory_rviz.rviz carries the RobotModel (/NS_1/robot_description) and
    # TF displays, retargeted at the bringup namespace.
    return Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        namespace=p['namespace'],
        arguments=['-d', rviz_config_for_namespace(p['namespace'])],
        parameters=[{'use_sim_time': use_sim_time}],
        output='log',
    )


def _record_bag_action():
    # Same recording as human.launch.py: recorded_bags/<run_name>
    return ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('rosbag_record')),
        cmd=[
            'ros2', 'bag', 'record',
            '-o', ['recorded_bags/', LaunchConfiguration('run_name')],
            '/NS_1/joint_states',
            '/NS_1/franka/joint_states',
            '/camera/camera/aligned_depth_to_color/camera_info',
            '/camera/camera/aligned_depth_to_color/image_raw',
            '/camera/camera/color/camera_info',
            '/camera/camera/color/image_raw',
            '/tf',
            '/tf_static',
        ],
        output='screen',
    )


def _launch_all(context):
    p = {
        'real': LaunchConfiguration('real').perform(context),
        'namespace': LaunchConfiguration('namespace').perform(context),
        'use_fake_hardware': LaunchConfiguration('use_fake_hardware').perform(context),
        'robot_ip': LaunchConfiguration('robot_ip').perform(context),
        'arm_id': LaunchConfiguration('arm_id').perform(context),
        'fake_sensor_commands': LaunchConfiguration('fake_sensor_commands').perform(context),
        'load_gripper': LaunchConfiguration('load_gripper').perform(context),
        'controllers_yaml': LaunchConfiguration('controllers_yaml').perform(context),
        'gazebo': LaunchConfiguration('gazebo').perform(context),
        'lpf_alpha': LaunchConfiguration('lpf_alpha').perform(context),
        'tau_max_scale': LaunchConfiguration('tau_max_scale').perform(context),
        'torque_command_topic': LaunchConfiguration('torque_command_topic').perform(context),
        'rt_pin_cpu': LaunchConfiguration('rt_pin_cpu').perform(context),
        'control_mode': LaunchConfiguration('control_mode').perform(context).strip().lower(),
        'human': LaunchConfiguration('human').perform(context),
        'human_bag': LaunchConfiguration('human_bag').perform(context).strip(),
        'gui': LaunchConfiguration('gui').perform(context),
        'simulator': LaunchConfiguration('simulator').perform(context).strip().lower(),
        'human_source': LaunchConfiguration('human_source').perform(context).strip().lower(),
        'twin_params': LaunchConfiguration('twin_params').perform(context).strip(),
        'obstacle_velocity_source': LaunchConfiguration('obstacle_velocity_source').perform(context),
        'vobs_in_hdot': LaunchConfiguration('vobs_in_hdot').perform(context),
        'human_prediction': LaunchConfiguration('human_prediction').perform(context).strip(),
        'human_prediction_s': LaunchConfiguration('human_prediction_s').perform(context).strip(),
        'human_k0_cbf': LaunchConfiguration('human_k0_cbf').perform(context).strip(),
        'human_k1_cbf': LaunchConfiguration('human_k1_cbf').perform(context).strip(),
        'run_name': LaunchConfiguration('run_name').perform(context),
        'commander': LaunchConfiguration('commander').perform(context).strip().lower(),
        'mpc_human_mode': LaunchConfiguration('mpc_human_mode').perform(context).strip().lower(),
        'mpc_margin_mode': LaunchConfiguration('mpc_margin_mode').perform(context).strip().lower(),
        'mpc_branches': LaunchConfiguration('mpc_branches').perform(context).strip(),
        'mpc_branch_step': LaunchConfiguration('mpc_branch_step').perform(context).strip(),
        'mpc_forecast_model': LaunchConfiguration('mpc_forecast_model').perform(context).strip(),
        'mpc_transit_scale': LaunchConfiguration('mpc_transit_scale').perform(context).strip(),
        'human_pose_model': LaunchConfiguration('human_pose_model').perform(context).strip().lower(),
        'mpc_profile': LaunchConfiguration('mpc_profile').perform(context).strip().lower() or 'full',
        'mpc_fast_hz': LaunchConfiguration('mpc_fast_hz').perform(context).strip(),
        'mpc_build_hz': LaunchConfiguration('mpc_build_hz').perform(context).strip(),
        'mpc_build_process': LaunchConfiguration('mpc_build_process').perform(context).strip().lower(),
        'mpc_cpus': LaunchConfiguration('mpc_cpus').perform(context).strip(),
        'mpc_nice': LaunchConfiguration('mpc_nice').perform(context).strip(),
        'mpc_rt': LaunchConfiguration('mpc_rt').perform(context).strip(),
        'resume_at_checkpoint': LaunchConfiguration('resume_at_checkpoint').perform(context).strip().lower(),
        'task_clock': LaunchConfiguration('task_clock').perform(context).strip().lower(),
        'task_z_offset': LaunchConfiguration('task_z_offset').perform(context).strip(),
    }
    if p['control_mode'] not in _CONTROL_MODES:
        raise RuntimeError(f"control_mode must be one of {_CONTROL_MODES}, got '{p['control_mode']}'")
    if p['commander'] not in _COMMANDERS:
        raise RuntimeError(f"commander must be one of {_COMMANDERS}, got '{p['commander']}'")
    if p['simulator'] not in _SIMULATORS:
        raise RuntimeError(f"simulator must be one of {_SIMULATORS}, got '{p['simulator']}'")
    if p['human_source'] not in _HUMAN_SOURCES:
        raise RuntimeError(f"human_source must be one of {_HUMAN_SOURCES}, got '{p['human_source']}'")
    twin = not _as_bool(p['real']) and p['simulator'] == 'python'
    if p['human_source'] == 'synthetic' and not twin:
        raise RuntimeError('human_source:=synthetic needs real:=false simulator:=python')

    real = _as_bool(p['real'])
    use_fake = real and _as_bool(p['use_fake_hardware'])
    if not real:
        # Simulation: the controller must skip the Franka-only service calls.
        p['gazebo'] = 'true'

    # ── Configurazione rt_torque_controller ─────────────────────────────────
    # is_real governa update_rate (1 kHz) e i gain Kp/Kd: vengono azzerati solo
    # per il mock hardware, che non integra la dinamica. Gazebo la integra (e
    # compensa g(q) come il firmware), quindi lì il feedback serve come sul
    # robot reale.
    rt_params = dict(
        is_real=not use_fake,
        arm_id=p['arm_id'],
        controller_type='torque',
        torque_command_topic=p['torque_command_topic'],
        gazebo=p['gazebo'],
        lpf_alpha=float(p['lpf_alpha']),
        tau_max_scale=float(p['tau_max_scale']),
        # The q̈ the PD integrates must be the one qddot_to_torque turns into τ_ff:
        # the CBF output with the filter, the nominal commander without it
        accel_topic=_QDDOT_SAFE_TOPIC if _cbf_enabled(p) else _QDDOT_NOM_TOPIC,
    )
    if not real and not twin:
        rt_params['d_gains'] = _SIM_D_GAINS   # Gazebo only: the twin keeps the real robot's gains
    controllers_yaml = pick_controllers_yaml(p['controllers_yaml'], use_fake, rt_params)
    cm_name = resolve_controller_manager_name(p['namespace'])

    if real:
        return _real_robot_actions(p, controllers_yaml, cm_name, use_fake)
    if twin:
        return _python_twin_actions(p, controllers_yaml)
    return _simulation_actions(p, controllers_yaml, cm_name)


def generate_launch_description():
    return LaunchDescription(
        declare_robot_args(_DEFAULTS)
        + declare_rt_torque_args(_DEFAULTS)
        + [
            DeclareLaunchArgument(
                'real',
                default_value='true',
                description='true = real FR3 (franka bringup); '
                            'false = Gazebo simulation'
            ),
            DeclareLaunchArgument(
                'simulator',
                default_value='gazebo',
                description='real:=false: gazebo = Gazebo + rt_torque_controller (C++); python = the FR3 '
                            'twin (franka_experiments/twin/torque_simulator.py): rt_torque_controller '
                            'law at 1 kHz, libfranka limits and delay, motors inertia, reflex, no Gazebo'
            ),
            DeclareLaunchArgument(
                'twin_params',
                default_value='',
                description="simulator:=python: a yaml of torque_simulator parameters on top of the controller's "
                            "(rt_torque_controller: ros__parameters: armature, mass_scale, joint_noise, "
                            "one_cycle_delay, real_time_factor, ...); '' = the twin's defaults"
            ),
            DeclareLaunchArgument(
                'torque_command_topic',
                default_value=str(_DEFAULTS.get('torque_command_topic', 'torque_cmd')),
                description='Topic for rt_torque_controller'
            ),
            DeclareLaunchArgument(
                'rt_pin_cpu',
                default_value=str(_DEFAULTS.get('rt_pin_cpu', '3')),
                description="Isolated CPU for the ros2_control RT thread ('' = no pinning)"
            ),
            DeclareLaunchArgument(
                'control_mode',
                default_value='nominal',
                description='nominal = commander q̈ straight to the torque chain; '
                            'cbf = through cbf_safety_filter'
            ),
            DeclareLaunchArgument(
                'commander',
                default_value='pick_place',
                description='pick_place = the pick & place OSC commander; mpc = mpc_commander tracking '
                            'its task preview (the pick & place node runs with reference_only)'
            ),
            DeclareLaunchArgument(
                'resume_at_checkpoint',
                default_value='',
                description="pick & place task after an interruption: true = merge back onto the task at its "
                            "point closest to the EE, before the next pick / place / home; false = back where "
                            "it stopped; '' = pick_place.yaml"
            ),
            DeclareLaunchArgument(
                'task_clock',
                default_value='',
                description="pick & place task clock: true = the task waits for the arm, false = it runs "
                            "on time and a skipped operation is retried next cycle; '' = pick_place.yaml"
            ),
            DeclareLaunchArgument(
                'task_z_offset',
                default_value='',
                description="[m] the whole pick & place task this much above the start pose (away from "
                            "the table; RISE_TO_HOME first); '' = pick_place.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_human_mode',
                default_value='',
                description="mpc_commander human_mode: prediction (CV forecast in the human rows) | "
                            "static (arm frozen, ablation) | learned (trained forecast); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_margin_mode',
                default_value='',
                description="mpc_commander margin_mode: sigma (from the Kalman covariance) | "
                            "conformal (calibrated online); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_branches',
                default_value='',
                description="mpc_commander n_branches: modes of the learned forecast the plan answers for "
                            "(mpc_human_mode:=learned); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_branch_step',
                default_value='',
                description="mpc_commander branch_step: inputs common to the branches, 10 = one plan answering "
                            "for every mode; '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_forecast_model',
                default_value='',
                description="mpc_commander forecast_model: file in config/ or absolute path (arm_forecast.npz: 3 modes, "
                            "arm_forecast_1mode.npz: 1 mode); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_transit_scale',
                default_value='',
                description="mpc_commander transit_scale: w_position times this where the task moves, full "
                            "where it stops (pick, place, home); 1 = the same at every step; '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'human_pose_model',
                default_value='',
                description="human_tracker pose model: rtmw (RTMW on the GPU, index on the fingertip) | "
                            "mediapipe (MediaPipe Pose, CPU); '' = human_params.yaml (rtmw)"
            ),
            DeclareLaunchArgument(
                'mpc_profile',
                default_value='full',
                description="config/mpc_<name>.yaml on top of mpc.yaml: kuka = the settings tested on the KUKA "
                            "(slew, trust region, early push, 1 s lookahead, ...); full = mpc.yaml alone"
            ),
            DeclareLaunchArgument(
                'mpc_fast_hz',
                default_value='250',
                description="mpc_commander fast_rate_hz: re-solve the QP at this rate between its builds "
                            "(e.g. 250); 0 = off; '' = mpc.yaml / profile"
            ),
            DeclareLaunchArgument(
                'mpc_build_hz',
                default_value='50',
                description="mpc_commander build_rate_hz: build the QP at this rate on the same dt grid "
                            "(e.g. 50); '' = mpc.yaml / profile"
            ),
            DeclareLaunchArgument(
                'mpc_build_process',
                default_value='true',
                description="mpc_commander build_process: true = the build in a child process (needs "
                            "mpc_fast_hz > 0); '' = mpc.yaml / profile"
            ),
            DeclareLaunchArgument(
                'mpc_cpus', default_value='',
                description="mpc_commander cpus: pin it and its build process (e.g. 0-2, not the FCI core); "
                            "'' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_nice', default_value='',
                description="mpc_commander nice (e.g. -10); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'mpc_rt', default_value='',
                description="mpc_commander rt_priority: SCHED_FIFO priority of its fast loop (e.g. 40); '' = mpc.yaml"
            ),
            DeclareLaunchArgument(
                'human',
                default_value='false',
                description='true = human-arm perception (tracker, distance, visualizer, logger)'
            ),
            DeclareLaunchArgument(
                'human_bag',
                default_value='/bags/cbf_final',
                description="real:=false with human:=true: bag whose camera topics are replayed "
                            "for the tracker; '' = no replay"
            ),
            DeclareLaunchArgument(
                'human_source',
                default_value='',
                description="human:=true: '' = the tracker (camera on the real robot, human_bag in "
                            "simulation); synthetic = synthetic_human, a scripted arm reaching next to the "
                            "pick point (real:=false simulator:=python only)"
            ),
            DeclareLaunchArgument(
                'obstacle_velocity_source',
                default_value='tracker',
                description='cbf_safety_filter: tracker (Kalman velocity from human_distance) | residual'
            ),
            DeclareLaunchArgument(
                'vobs_in_hdot',
                default_value='false',
                description='cbf_safety_filter: signed tracked velocity inside ḣ. Off by default as in '
                            'fr3_control.yaml: the raw Kalman velocity is noisy on a still person '
                            '(~0.16 m/s median at sigma_a = 3) and a "receding" sample relaxes the row'
            ),
            DeclareLaunchArgument(
                'human_prediction',
                default_value='',
                description='cbf_safety_filter: soft prediction rows of the human rows (where the limb '
                            'will be along its Kalman velocity, own cheap slack; enable_human_prediction). '
                            "true | false, '' = fr3_control.yaml (on), cbf_shield.yaml (off) with commander:=mpc"
            ),
            DeclareLaunchArgument(
                'human_prediction_s',
                default_value='',
                description="cbf_safety_filter: horizon [s] of the soft prediction rows "
                            "(human_prediction_horizon_s); '' = fr3_control.yaml"
            ),
            DeclareLaunchArgument(
                'human_k0_cbf',
                default_value='',
                description="cbf_safety_filter: HOCBF k0 of the human rows only (extra_k0_cbf); "
                            "'' = fr3_control.yaml, 0 = the global k0_cbf"
            ),
            DeclareLaunchArgument(
                'human_k1_cbf',
                default_value='',
                description="cbf_safety_filter: HOCBF k1 of the human rows only (extra_k1_cbf); "
                            "'' = fr3_control.yaml, 0 = the global k1_cbf"
            ),
            DeclareLaunchArgument(
                'run_name',
                default_value=time.strftime('%Y%m%d_%H%M%S'),
                description='human_logging output folder experiment_logs/<control_mode>/<run_name>'
            ),
            DeclareLaunchArgument(
                'gui',
                default_value='true',
                description='real:=false: false = Gazebo server only and no RViz (headless batch runs)'
            ),
            DeclareLaunchArgument(
                'rosbag_record',
                default_value='false',
                description='true = ros2 bag record into recorded_bags/<run_name> (as human.launch.py)'
            ),
            OpaqueFunction(function=_launch_all),
            _record_bag_action(),
        ]
    )