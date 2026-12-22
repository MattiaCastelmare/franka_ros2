"""The Franka FR3 driver for handover, without a CBF filter.

  ros2 launch franka_thales_experiments fr3_robot.launch.py [robot_ip:=...] [use_fake_hardware:=true]

  franka_bringup franka.launch.py      libfranka driver, joint_state_broadcaster (/NS_1/franka/joint_states, 1 kHz), Franka Hand
  rt_torque_controller (1 kHz, C++)    q_des, qdot_des integrated from the joint acceleration of ruckig_follower (/NS_1/qddot_nom),
                                       tau = tau_ff + Kp (q_des - q) + Kd (qdot_des - qdot), firmware velocity envelope; gravity by the robot
  qddot_to_torque                      tau_ff = M(q) qddot + C(q, qdot) qdot of the same /NS_1/qddot_nom (its input remapped from
                                       /NS_1/qddot_safe: no CBF filter in between, the user's choice of 1/12)
controller:=trajectory uses the joint_trajectory_controller in place of
rt_torque_controller, for the hand-eye calibration. Torque commands with Franka's own gains (franka_fr3_moveit_config
fr3_ros_controllers.yaml); with use_fake_hardware, position commands (the mock has no dynamics).
The CBF safety filter of franka_experiments (torque_control_stack.launch.py) is NOT started: the acceleration of the follower reaches the
controller at 1 kHz. Built on franka_experiments' launch helpers (utils/launch_support.py), as torque_control_stack.launch.py."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# p, d per joint: franka_fr3_moveit_config/config/fr3_ros_controllers.yaml
_TRAJECTORY_GAINS = [(600., 30.), (600., 30.), (600., 30.), (600., 30.), (250., 10.), (150., 10.), (50., 5.)]


def trajectory_controllers_yaml(arm_id, fake):
    """controller_manager + joint_trajectory_controller of the 7 joints."""
    import yaml
    joints = [f'{arm_id}_joint{i}' for i in range(1, 8)]
    manager = {'update_rate': 100 if fake else 1000,
               'joint_trajectory_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'},
               'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    jtc = {'joints': joints, 'command_interfaces': ['position' if fake else 'effort'], 'state_interfaces': ['position', 'velocity']}
    if not fake:
        manager['thread_priority'] = 85
        manager['franka_robot_state_broadcaster'] = {'type': 'franka_robot_state_broadcaster/FrankaRobotStateBroadcaster'}
        jtc['gains'] = {j: {'p': p, 'd': d, 'i': 0.0, 'i_clamp': 1.0} for j, (p, d) in zip(joints, _TRAJECTORY_GAINS)}
    nodes = {'controller_manager': {'ros__parameters': manager}, 'joint_trajectory_controller': {'ros__parameters': jtc}}
    if not fake:
        nodes['franka_robot_state_broadcaster'] = {'ros__parameters': {
            'lock_try_count': 200, 'lock_sleep_interval': 50, 'lock_log_error': False, 'lock_update_success': True}}
    return yaml.safe_dump({'/**': nodes}, sort_keys=False)


def _setup(context):
    from franka_experiments.utils.launch_support import (generate_rt_controllers_yaml, resolve_controller_manager_name,
                                                         write_temp_yaml)
    a = lambda k: LaunchConfiguration(k).perform(context)
    fake = a('use_fake_hardware') == 'true'
    controller = a('controller')
    if controller not in ('velocity', 'trajectory'):
        raise RuntimeError(f"controller must be velocity or trajectory, not '{controller}'")
    trajectory = controller == 'trajectory'
    yaml_path = write_temp_yaml(trajectory_controllers_yaml(a('arm_id'), fake) if trajectory else generate_rt_controllers_yaml(
        is_real=not fake, arm_id=a('arm_id'), controller_type='torque', torque_command_topic='/NS_1/torque_cmd',
        accel_topic='/NS_1/qddot_nom'))
    poses = not trajectory and context.launch_configurations.get('poses', 'false') == 'true'
    if poses:   # 22/12 ("go home" / "go work" as on the KUKA): the trajectory controller loaded too, inactive (voice_commands switches)
        import yaml
        nodes = {}
        with open(yaml_path) as f:   # the generated file repeats the '/**' key: its blocks merged
            blocks = ['/**:' + part for part in f.read().split('\n/**:')[1:]]
        for block in blocks + [trajectory_controllers_yaml(a('arm_id'), fake)]:
            for node, content in yaml.safe_load(block)['/**'].items():
                for key, value in content['ros__parameters'].items():   # the first block wins (the torque controller's own settings)
                    nodes.setdefault(node, {'ros__parameters': {}})['ros__parameters'].setdefault(key, value)
        both = {'/**': nodes}
        yaml_path = write_temp_yaml(yaml.safe_dump(both, sort_keys=False))
    cm = resolve_controller_manager_name(a('namespace'))
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py']).perform(context)),
        launch_arguments={'arm_id': a('arm_id'), 'robot_ip': a('robot_ip'), 'namespace': a('namespace'),
                          'use_fake_hardware': a('use_fake_hardware'), 'fake_sensor_commands': 'false',
                          'load_gripper': a('load_gripper'), 'controllers_yaml': yaml_path}.items())
    world_tf = Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_robot_base_tf', output='log',
                    arguments=['--x', '0', '--y', '0', '--z', '0', '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                               '--frame-id', 'world', '--child-frame-id', 'base'])
    if trajectory:
        jtc = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['joint_trajectory_controller', '--controller-manager', cm, '--controller-manager-timeout', '30'])
        return [bringup, TimerAction(period=1.0, actions=[world_tf]), TimerAction(period=float(a('control_delay_s')), actions=[jtc])]
    dynamics = Node(package='franka_experiments', executable='qddot_to_torque', name='qddot_to_torque', output='screen',
                    remappings=[('/NS_1/qddot_safe', '/NS_1/qddot_nom')],
                    additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['rt_torque_controller', '--controller-manager', cm, '--controller-manager-timeout', '30'])
    controllers = [spawner]
    if poses:
        controllers.append(Node(package='controller_manager', executable='spawner', output='screen',
                                arguments=['joint_trajectory_controller', '--inactive', '--controller-manager', cm,
                                           '--controller-manager-timeout', '30']))
    # The real hand exposes Move/Grasp actions. The manager uses the SetBool adapter.
    # Fake hardware only publishes finger joints and has no action servers.
    if not fake and a('load_gripper') == 'true':
        controllers.append(Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=['gripper_controller', '--controller-manager', cm,
                       '--controller-type', 'franka_rt_controllers/GripperController',
                       '--param-file', PathJoinSubstitution([FindPackageShare('franka_rt_controllers'), 'config',
                                                             'gripper_controller.yaml']).perform(context),
                       '--controller-manager-timeout', '30']))
    return [bringup, TimerAction(period=1.0, actions=[world_tf]), TimerAction(period=2.0, actions=[dynamics]),
            TimerAction(period=float(a('control_delay_s')), actions=controllers)]



def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm_id', default_value='fr3'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.10'),   # franka_experiments launch_defaults.yaml
        DeclareLaunchArgument('namespace', default_value='NS_1'),   # as the FR3 lab runs: /NS_1/franka/joint_states, /NS_1/qddot_nom ...
        DeclareLaunchArgument('use_fake_hardware', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('controller', default_value='velocity',
                              description='velocity: the handover (rt_torque_controller); trajectory: the hand-eye calibration'),
        DeclareLaunchArgument('poses', default_value='false', choices=['true', 'false'],
                              description="22/12: with controller:=velocity, also the trajectory controller (inactive) for pose_server"),
        DeclareLaunchArgument('load_gripper', default_value='true', description='the Franka Hand (its gripper node and service)'),
        DeclareLaunchArgument('control_delay_s', default_value='4.0', description='the 1 kHz loop starts after the dynamics node'),
        OpaqueFunction(function=_setup),
    ])
