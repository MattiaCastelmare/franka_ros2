"""The FR3 twin with the KUKA's structure (1/12/2026): franka_thales_experiments on the simulated FR3.

  ros2 launch /ros2_ws/src/gemello/sim_franka.launch.py objects:=ball trials:=1

The same world and scenario as gemello/sim.launch.py (mujoco_world.py: the FR3 at 1 kHz with its torque controller and firmware
limits, D455 60 Hz, D405 30 Hz; grasp_sim.py: the person, the simulated tracker and detections, the Franka Hand service, the
scores), but the robot's pipeline is the KUKA's one for the FR3:
  hand_tracker   the tracker's stages (Kalman, hand state, distance + observer) on the simulated raw tracker (--raw-input)
  grasp pose     scripts/grasp_pose_rl.py pose (the FR3 RL grasp, gq5n2) with franka_thales_msgs
  handover_manager  the brain (phases, world state, follow, grasp cycle of the Franka Hand: follow/franka_hand.py)
  ruckig_follower   the planner: IK (7 joints, null space) + Ruckig, joint acceleration at 1 kHz to the torque controller
grasp_sim runs with GRASP_SIM_MSGS=franka_thales_msgs (its messages and the brain's phase names). ROS_DOMAIN_ID 87, localhost only.
Extra arguments of the grasp node in POSE_ARGS, of the brain in BRAIN_ARGS (environment), as -p name:=value.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

HERE = '/ros2_ws/src/grasp_sim'
THALES = '/ros2_ws/src/franka_thales_experiments/scripts/'
XACRO = ['xacro ', PathJoinSubstitution([FindPackageShare('franka_description'), 'robots', 'fr3', 'fr3.urdf.xacro']),
         ' hand:=true ee_id:=franka_hand']


def generate_launch_description():
    arg = LaunchConfiguration
    sim_time = {'use_sim_time': True}
    hand_yaml = PathJoinSubstitution([FindPackageShare('franka_thales_experiments'), 'config', 'hand_tracking.yaml'])
    env = {'GRASP_SIM_MSGS': 'franka_thales_msgs'}
    scenario = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'grasp_sim.py'), '--ros-args', '-p', 'use_sim_time:=true',
             '-p', ['objects:=', arg('objects')], '-p', ['trials:=', arg('trials')], '-p', ['seed:=', arg('seed')],
             '-p', 'mode:=handover', '-p', ['grasps:=', arg('grasps')],   # 10/12: oracle = the scene's ideal grasps (diagnosis)
             '-p', ['detect_s:=', arg('detect_s')], '-p', ['detect_lag_s:=', arg('detect_lag_s')],
             '-p', ['hand_replay:=', arg('hand_replay')], '-p', ['hand_replay_windows:=', arg('hand_replay_windows')],
             '-p', ['sway_m:=', arg('sway_m')], '-p', ['sway_hz:=', arg('sway_hz')]],
        additional_env=env, output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('objects', default_value='ball'),
        DeclareLaunchArgument('grasps', default_value='hggd'),
        DeclareLaunchArgument('trials', default_value='1'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('detect_s', default_value='0.033'),     # the YOLO of object_in_hand at the D405 rate
        DeclareLaunchArgument('detect_lag_s', default_value='0.02'),
        DeclareLaunchArgument('hand_replay', default_value='none'),
        DeclareLaunchArgument('hand_replay_windows', default_value='none'),
        DeclareLaunchArgument('sway_m', default_value='0.0015'), DeclareLaunchArgument('sway_hz', default_value='0.5'),
        DeclareLaunchArgument('viewer', default_value='false'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '87')),   # 10/12: DOMINIO of simula.py (twins side by side)
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        # world
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'mujoco_world.py'), '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', ['viewer:=', arg('viewer')]], additional_env={'MUJOCO_GL': 'egl'}, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(XACRO), value_type=str), **sim_time}],
             remappings=[('joint_states', '/NS_1/joint_states')]),
        # perception: the tracker's stages on the simulated raw tracker
        Node(package='franka_thales_experiments', executable='hand_tracker', output='screen',   # no name=: it would rename the distance stage (a 2nd node) too
             arguments=['--raw-input', '/handover/hand_tracking_raw'], parameters=[hand_yaml, sim_time]),
        # the grasp pose (FR3 RL grasp); not with grasps:=oracle (10/12: the scene publishes the ideal grasps instead)
        ExecuteProcess(cmd=['python3', THALES + 'grasp_pose_rl.py', 'pose', '--ros-args', '-p', 'use_sim_time:=true',
                            *os.environ.get('POSE_ARGS', '').split()], output='screen',
                       condition=UnlessCondition(PythonExpression(["'", arg('grasps'), "' == 'oracle'"]))),
        # brain and planner
        Node(package='franka_thales_experiments', executable='handover_manager', output='screen',
             parameters=[{**sim_time, 'enabled': True, 'grasp_enabled': True}],
             arguments=['--ros-args', *os.environ.get('BRAIN_ARGS', '').split()] if os.environ.get('BRAIN_ARGS') else []),
        # 8/12: FOLLOWER_ARGS (environment, -p name:=value): the planner's settings, e.g. the null-space terms of the redundancy
        Node(package='franka_thales_experiments', executable='ruckig_follower', output='screen', parameters=[sim_time],
             arguments=['--ros-args', *os.environ.get('FOLLOWER_ARGS', '').split()] if os.environ.get('FOLLOWER_ARGS') else []),
        scenario,
        RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown(reason='trials done'))])),
    ])
