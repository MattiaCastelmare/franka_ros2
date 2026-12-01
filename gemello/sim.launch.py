"""Grasp simulation: the handover grasp pipeline on a simulated FR3, D455 and D405 (MuJoCo here, Isaac Sim on a big GPU).

  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py                         # MuJoCo, 3 x 4 objects, windows
  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py objects:=cup trials:=5
  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py mode:=present        # the D405 bag: objects shown, robot still
  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py viewer:=false rviz:=false  # batch
  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py grasps:=oracle          # ideal grasps: control only
  ros2 launch /ros2_ws/src/grasp_sim/grasp_sim.launch.py sim:=isaac              # then isaac_world.py (its docstring)

Nodes of the pipeline, unchanged and with their parameters (config/hand_tracking.yaml), on the simulation clock:
kalman_hand, hand_state_estimator, distance_handover_estimator, handover_grasp.py pose (HGGD on the D405) and
executor (the grasp cycle), hand_visualizer (the two annotated images of config/hand_tracker.rviz).
Simulated: the world (mujoco_world.py / isaac_world.py) and grasp_sim.py (the user, tracker + Hands23 as ground truth,
gripper service, scores). Isolated as the replays: ROS_DOMAIN_ID 87, localhost only. Ends with the summary of the
trials (.hand_tmp/grasp_sim/<date>/).
"""

import os
import subprocess

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from franka_experiments.utils.active_hand_selector import x_display_env

HERE = '/ros2_ws/src/grasp_sim'
SCRIPTS = '/ros2_ws/src/franka_experiments/scripts/'
XACRO = ['xacro ', PathJoinSubstitution([FindPackageShare('franka_description'), 'robots', 'fr3', 'fr3.urdf.xacro']),
         ' hand:=true ee_id:=franka_hand']  # as handover_sim.launch.py (the commander's Pinocchio model)


def isaac_urdf(context):
    """The URDF for the Isaac Sim importer, meshes from the source tree (the Isaac container mounts the same path)."""
    share = FindPackageShare('franka_description').perform(context)
    urdf = subprocess.run(['xacro', os.path.join(share, 'robots', 'fr3', 'fr3.urdf.xacro'), 'hand:=true',
                           'ee_id:=franka_hand'], check=True, capture_output=True, text=True).stdout
    path = os.path.join(HERE, '..', '.hand_tmp', 'grasp_sim', 'fr3.urdf')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as file:
        file.write(urdf.replace('package://franka_description/', os.path.join(HERE, '..', 'franka_description', '')))
    return []


def generate_launch_description():
    arg = LaunchConfiguration
    yaml = PathJoinSubstitution([FindPackageShare('franka_experiments'), 'config', 'hand_tracking.yaml'])
    sim_time = {'use_sim_time': True}

    def pipeline_node(executable, **kwargs):
        return Node(package='franka_experiments', executable=executable, output='screen',
                    parameters=[yaml, sim_time], **kwargs)

    scenario = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'grasp_sim.py'), '--ros-args', '-p', 'use_sim_time:=true',
             '-p', ['objects:=', arg('objects')], '-p', ['trials:=', arg('trials')], '-p', ['seed:=', arg('seed')],
             '-p', ['mode:=', arg('mode')], '-p', ['grasps:=', arg('grasps')],
             '-p', ['detect_s:=', arg('detect_s')], '-p', ['detect_lag_s:=', arg('detect_lag_s')],
             '-p', ['drift_m:=', arg('drift_m')], '-p', ['table_pose:=', arg('table_pose')], '-p', ['orient:=', arg('orient')], '-p', ['hand_replay:=', arg('hand_replay')], '-p', ['hand_replay_windows:=', arg('hand_replay_windows')],
             '-p', ['sway_m:=', arg('sway_m')], '-p', ['sway_hz:=', arg('sway_hz')]],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='mujoco', choices=['mujoco', 'isaac']),
        DeclareLaunchArgument('objects', default_value='ball,screwdriver,pen,cup'),
        DeclareLaunchArgument('trials', default_value='3'),   # per object (present: poses per object)
        DeclareLaunchArgument('mode', default_value='handover', choices=['handover', 'present', 'table']),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('grasps', default_value='hggd', choices=['hggd', 'oracle']),
        DeclareLaunchArgument('detect_s', default_value='0.25'),  # Hands23 cadence on the D405 (5090: 0.1)
        DeclareLaunchArgument('detect_lag_s', default_value='0.25'),  # its frame age (5090: 0.075)
        DeclareLaunchArgument('orient', default_value='random'),  # hand orientation: random | grid (grasp_sim.ORIENT_GRID)
        DeclareLaunchArgument('table_pose', default_value='default'),  # mode table: default | varied | edge
        DeclareLaunchArgument('hand_replay', default_value='none'),
        DeclareLaunchArgument('hand_replay_windows', default_value='none'),  # 12/11: 'a:b,c:d' windows of the npz, one per trial (KUKA lab runs)  # npz of hand_replay_from_bag.py: real hand tremor + occlusion
        DeclareLaunchArgument('sway_m', default_value='0.003'), DeclareLaunchArgument('sway_hz', default_value='0.4'),  # the giving hand's sway
        DeclareLaunchArgument('drift_m', default_value='0.0'),  # hand moved this much when APPROACH starts  # oracle: ideal grasps
        DeclareLaunchArgument('viewer', default_value='true'),  # MuJoCo window
        DeclareLaunchArgument('rviz', default_value='true'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '87'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),

        # world
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'mujoco_world.py'), '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', ['viewer:=', arg('viewer')]],
                       additional_env={'MUJOCO_GL': 'egl', **x_display_env()}, output='screen',
                       condition=LaunchConfigurationEquals('sim', 'mujoco')),
        OpaqueFunction(function=isaac_urdf, condition=LaunchConfigurationEquals('sim', 'isaac')),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(XACRO), value_type=str), **sim_time}],
             remappings=[('joint_states', '/NS_1/joint_states')]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='fr3_link0_to_base', output='log',
             arguments=['--frame-id', 'fr3_link0', '--child-frame-id', 'base']),

        # pipeline (the tracker and Hands23 are grasp_sim.py)
        pipeline_node('kalman_hand'),
        pipeline_node('hand_state_estimator'),
        pipeline_node('distance_handover_estimator', name='distance_handover_estimator'),
        ExecuteProcess(cmd=['python3', os.environ.get('POSE_SCRIPT') or SCRIPTS + 'handover_grasp.py', 'pose', '--ros-args', '-p', 'use_sim_time:=true', *os.environ.get('POSE_ARGS', '').split()],
                       output='screen',
                       condition=LaunchConfigurationEquals('grasps', 'hggd')),
        ExecuteProcess(cmd=['python3', os.environ.get('EXEC_SCRIPT') or SCRIPTS + 'handover_grasp.py', '--ros-args', '-r',
                            '__node:=handover_qddot_commander', '-p', 'use_sim_time:=true', '-p', 'follow_hand:=true',
                            '-p', 'gripper_service:=/NS_1/gripper_controller/set_gripper', *os.environ.get('EXEC_ARGS', '').split()],
                       output='screen'),
        Node(package='franka_experiments', executable='hand_visualizer', output='screen', parameters=[sim_time],
             remappings=[('/handover/hand_debug_image_raw', '/camera/camera/color/image_raw'),
                         ('/handover/gripper_debug_image_raw', '/d405/d405/color/image_raw')]),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(arg('rviz')),
             additional_env=x_display_env(), parameters=[sim_time],
             arguments=['-d', PathJoinSubstitution([FindPackageShare('franka_experiments'), 'config',
                                                    'hand_tracker.rviz'])]),

        scenario,
        RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown())])),
    ])
