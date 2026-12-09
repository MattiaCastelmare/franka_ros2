"""The FR3 driver for the handover (1/12/2026): the KUKA's iisy.launch.py controller:=velocity for the Franka FR3, no CBF.

  ros2 launch franka_thales_experiments fr3_robot.launch.py [robot_ip:=...] [use_fake_hardware:=true]

  franka_bringup franka.launch.py      libfranka driver, joint_state_broadcaster (/NS_1/franka/joint_states, 1 kHz), Franka Hand
  rt_torque_controller (1 kHz, C++)    q_des, qdot_des integrated from the joint acceleration of ruckig_follower (/NS_1/qddot_nom),
                                       tau = tau_ff + Kp (q_des - q) + Kd (qdot_des - qdot), firmware velocity envelope; gravity by the robot
  qddot_to_torque                      tau_ff = M(q) qddot + C(q, qdot) qdot of the same /NS_1/qddot_nom (its input remapped from
                                       /NS_1/qddot_safe: no CBF filter in between, the user's choice of 1/12)
The CBF safety filter of franka_experiments (torque_control_stack.launch.py) is NOT started: the acceleration of the follower reaches the
controller at 1 kHz. Built on franka_experiments' launch helpers (utils/launch_support.py), as torque_control_stack.launch.py."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _setup(context):
    from franka_experiments.utils.launch_support import (generate_rt_controllers_yaml, resolve_controller_manager_name,
                                                         write_temp_yaml)
    a = lambda k: LaunchConfiguration(k).perform(context)
    fake = a('use_fake_hardware') == 'true'
    yaml_path = write_temp_yaml(generate_rt_controllers_yaml(
        is_real=not fake, arm_id=a('arm_id'), controller_type='torque', torque_command_topic='/NS_1/torque_cmd',
        accel_topic='/NS_1/qddot_nom'))
    cm = resolve_controller_manager_name(a('namespace'))
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('franka_bringup'), 'launch', 'franka.launch.py']).perform(context)),
        launch_arguments={'arm_id': a('arm_id'), 'robot_ip': a('robot_ip'), 'namespace': a('namespace'),
                          'use_fake_hardware': a('use_fake_hardware'), 'fake_sensor_commands': 'false',
                          'load_gripper': a('load_gripper'), 'controllers_yaml': yaml_path}.items())
    world_tf = Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_robot_base_tf', output='log',
                    arguments=['--x', '0', '--y', '0', '--z', '0', '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                               '--frame-id', 'world', '--child-frame-id', 'base'])
    dynamics = Node(package='franka_experiments', executable='qddot_to_torque', name='qddot_to_torque', output='screen',
                    remappings=[('/NS_1/qddot_safe', '/NS_1/qddot_nom')],
                    additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
    spawner = Node(package='controller_manager', executable='spawner', output='screen',
                   arguments=['rt_torque_controller', '--controller-manager', cm, '--controller-manager-timeout', '30'])
    return [bringup, TimerAction(period=1.0, actions=[world_tf]), TimerAction(period=2.0, actions=[dynamics]),
            TimerAction(period=float(a('control_delay_s')), actions=[spawner])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('arm_id', default_value='fr3'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.10'),   # franka_experiments launch_defaults.yaml
        DeclareLaunchArgument('namespace', default_value='NS_1'),   # as the FR3 lab runs: /NS_1/franka/joint_states, /NS_1/qddot_nom ...
        DeclareLaunchArgument('use_fake_hardware', default_value='false'),
        DeclareLaunchArgument('load_gripper', default_value='true', description='the Franka Hand (its gripper node and service)'),
        DeclareLaunchArgument('control_delay_s', default_value='4.0', description='the 1 kHz loop starts after the dynamics node'),
        OpaqueFunction(function=_setup),
    ])
