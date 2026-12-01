#!/usr/bin/env python3
"""Handover in simulation: the bag's main camera drives the perception pipeline, a kinematic FR3 runs
the handover commander (no robot, no Gazebo).

  bag (D455, bag clock) -> human_hand_tracker -> kalman_hand -> hand_state_estimator
                        -> distance_handover_estimator, grasp, hand_visualizer, hand_logger
  handover commander (or grasp executor) -> qddot_nom -> handover_sim_robot -> joint states, TF
The simulated robot starts from the pose of the real one at the start of the bag; its gripper tip is
drawn on /handover/hand_debug_image (cyan) and the robot model is shown in RViz.

Limits: open loop (the person in the bag reacts to the real robot, not to the simulated one); ideal
tracking of qddot (no torque controller dynamics, no contacts). The D405 is not used: its images were
taken from the pose of the real robot.

  ros2 launch franka_experiments handover_sim.launch.py
  ros2 launch franka_experiments handover_sim.launch.py follow_hand:=false              # hold the start pose
  ros2 launch franka_experiments handover_sim.launch.py grasp_executor:=true start_grasp:=true start_grasp_pose:=true
Node parameters: config/hand_tracking.yaml, as in hand_tracker.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from franka_experiments.utils.active_hand_selector import x_display_env

SCRIPTS = '/ros2_ws/src/franka_experiments/scripts/'
GRIPPER_SERVICE = '/NS_1/gripper_controller/set_gripper'
JOINT_STATES = '/NS_1/joint_states'  # topics.joint_states_topic of config/fr3_control.yaml

# main camera only (current and legacy naming); the robot joint states of the bag are remapped to
# /bag/joint_states, read once by handover_sim_robot for the start pose; /tf is left out (the robot TF
# comes from the simulated robot)
BAG_TOPICS = [
    *[f'{ns}/{topic}' for ns in ('/camera/camera', '/camera') for topic in (
        'color/image_raw', 'color/camera_info', 'aligned_depth_to_color/image_raw',
        'aligned_depth_to_color/camera_info', 'extrinsics/depth_to_color')],
    '/NS_1/franka/joint_states', '/NS_1/joint_states',
]
BAG_REMAP = ['/NS_1/franka/joint_states:=/bag/joint_states', '/NS_1/joint_states:=/bag/joint_states']


def generate_launch_description():
    arg = LaunchConfiguration
    share = FindPackageShare('franka_experiments')
    hand_tracking_yaml = PathJoinSubstitution([share, 'config', 'hand_tracking.yaml'])

    def pipeline_node(executable, overrides=None, yaml=True, **kwargs):
        return Node(package='franka_experiments', executable=executable, output='screen',
                    parameters=(([hand_tracking_yaml] if yaml else [])
                                + [{'use_sim_time': True, **(overrides or {})}]),
                    **kwargs)

    # same xacro arguments as utils/kinematics.generate_urdf_from_xacro (the commander's Pinocchio model)
    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([FindPackageShare('franka_description'), 'robots', 'fr3',
                                                 'fr3.urdf.xacro']),
                 ' hand:=true ee_id:=franka_hand']),
        value_type=str)

    commander_args = ['--ros-args', '-r', '__node:=handover_qddot_commander', '-p', 'use_sim_time:=true',
                      '-p', ['follow_hand:=', arg('follow_hand')], '-p', f'gripper_service:={GRIPPER_SERVICE}',
                      '-p', ['pregrasp_m:=', arg('pregrasp_m')]]

    return LaunchDescription([
        # isolated from the lab network, as hand_tracker.launch.py: export ROS_DOMAIN_ID=73 to see the topics
        DeclareLaunchArgument('isolate', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '73', condition=IfCondition(arg('isolate'))),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1', condition=IfCondition(arg('isolate'))),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),

        # a bag recorded with the active calibration of config/camera_extrinsics.yaml (2026-10-05 or later)
        DeclareLaunchArgument('bag_path', default_value='/ros2_ws/src/rosbags_external/handover_20261005_160359'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        # true: follow the palm (+ standoff_m in z); false: hold the start pose (+ test_offset_xyz)
        DeclareLaunchArgument('follow_hand', default_value='true'),
        # grasp cycle (handover_grasp.py executor) instead of the handover commander
        DeclareLaunchArgument('grasp_executor', default_value='false'),
        DeclareLaunchArgument('pregrasp_m', default_value='0.25'),  # executor standoff
        DeclareLaunchArgument('start_grasp', default_value='false'),
        DeclareLaunchArgument('start_grasp_pose', default_value='false'),
        DeclareLaunchArgument('arm_bridge_s', default_value='1.0'),
        DeclareLaunchArgument('hand_detector', default_value='rtmw'),
        DeclareLaunchArgument('rtmw_mode', default_value='lightweight'),
        DeclareLaunchArgument('start_logger', default_value='true'),
        DeclareLaunchArgument('start_rviz', default_value='true'),

        # simulated robot: kinematic FR3 + its TF, base alias as on the real robot
        ExecuteProcess(cmd=['python3', SCRIPTS + 'handover_sim_robot.py', '--ros-args',
                            '-p', 'use_sim_time:=true', '-p', f'gripper_service:={GRIPPER_SERVICE}'],
                       output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
             remappings=[('joint_states', JOINT_STATES)]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='fr3_link0_to_hand_base_tf',
             output='log',
             arguments=['--x', '0', '--y', '0', '--z', '0', '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                        '--frame-id', 'fr3_link0', '--child-frame-id', 'base']),

        # perception pipeline (gripper camera off: see the module docstring)
        pipeline_node('human_hand_tracker', {
            'arm_bridge_s': ParameterValue(arg('arm_bridge_s'), value_type=float),
            'hand_detector': ParameterValue(arg('hand_detector'), value_type=str),
            'rtmw_mode': ParameterValue(arg('rtmw_mode'), value_type=str),
            'gripper_camera': False}),
        pipeline_node('kalman_hand'),
        pipeline_node('hand_state_estimator'),
        pipeline_node('distance_handover_estimator', name='distance_handover_estimator'),
        pipeline_node('grasp', yaml=False, condition=IfCondition(arg('start_grasp'))),
        ExecuteProcess(cmd=['python3', SCRIPTS + 'handover_grasp.py', 'pose',  # D405 images: real robot, not sim
                            '--ros-args', '-p', 'use_sim_time:=true', '-p', 'gripper_camera:=false'],
                       output='screen', condition=IfCondition(arg('start_grasp_pose'))),
        pipeline_node('hand_visualizer', yaml=False),
        pipeline_node('hand_logger', condition=IfCondition(arg('start_logger'))),

        # the same commander scripts as robot_handover.launch.py, on the bag clock
        ExecuteProcess(cmd=['python3', SCRIPTS + 'handover_qddot_commander.py', *commander_args],
                       output='screen', condition=UnlessCondition(arg('grasp_executor'))),
        ExecuteProcess(cmd=['python3', SCRIPTS + 'handover_grasp.py', *commander_args],
                       output='screen', condition=IfCondition(arg('grasp_executor'))),

        Node(package='rviz2', executable='rviz2', output='screen', condition=IfCondition(arg('start_rviz')),
             additional_env=x_display_env(),
             arguments=['-d', PathJoinSubstitution([share, 'config', 'handover_sim.rviz'])],
             parameters=[{'use_sim_time': True}]),

        # bag replay after the nodes are up; /clock at 200 Hz for the 100 Hz commander and its 200 Hz robot
        TimerAction(period=3.0, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', arg('bag_path'), '--clock', '200', '--rate', arg('rate'),
                 '--topics', *BAG_TOPICS, '--remap', *BAG_REMAP],
            output='screen')]),
    ])
