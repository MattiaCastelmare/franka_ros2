"""The FR3 twin: the real robot's pipeline (franka_thales_experiments) on the simulated FR3, in lockstep.

  ros2 launch /ros2_ws/src/gemello/sim_franka.launch.py objects:=ball trials:=1 seed:=0     (tools/fr3_twin/gemello.sh runs it)

Processes, in the order of the data:
  mujoco_world.py   the world: the FR3 at 1 kHz with its torque controller and firmware limits, the person, the objects, the D455
                    (60 Hz) and D405 (20 Hz) images, masks and /tf; the lockstep master (the clock waits for every node)
  grasp_sim.py      the scenario: the person's offers, the simulated tracker and detections, the Franka Hand service, the scores
  hand_tracker      the tracker's stages (Kalman, hand state, distance + observer) on the simulated raw tracker (--raw-input)
  grasp_pose_rl.py  the grasp node (rules + evaluator), arguments in POSE_ARGS (environment, -p name:=value)
  handover_manager  the brain (phases, follow, grasp cycle of the Franka Hand), arguments in BRAIN_ARGS
  ruckig_follower   the planner (IK + Ruckig, joint accelerations to the torque controller), arguments in FOLLOWER_ARGS
Lockstep (grasp_sim/lockstep_site): every Python process runs its callbacks at the world's clock ticks in a fixed order, so the same
seed gives the same run; robot_state_publisher's /tf comes from the world (urdf_tf.py).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

HERE = '/ros2_ws/src/grasp_sim'
THALES = '/ros2_ws/src/franka_thales_experiments/scripts/'
XACRO = ['xacro ', PathJoinSubstitution([FindPackageShare('franka_description'), 'robots', 'fr3', 'fr3.urdf.xacro']),
         ' hand:=true ee_id:=franka_hand']


def ros_args(var):
    """-p name:=value arguments from an environment variable."""
    return ['--ros-args', *os.environ[var].split()] if os.environ.get(var) else []


def generate_launch_description():
    arg = LaunchConfiguration
    sim_time = {'use_sim_time': True}
    hand_yaml = PathJoinSubstitution([FindPackageShare('franka_thales_experiments'), 'config', 'hand_tracking.yaml'])
    scenario = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'grasp_sim.py'), '--ros-args', '-p', 'use_sim_time:=true',
             '-p', ['objects:=', arg('objects')], '-p', ['trials:=', arg('trials')], '-p', ['seed:=', arg('seed')],
             '-p', ['detect_s:=', arg('detect_s')], '-p', ['detect_lag_s:=', arg('detect_lag_s')],
             '-p', ['sway_m:=', arg('sway_m')], '-p', ['sway_hz:=', arg('sway_hz')]],
        additional_env={'GRASP_SIM_MSGS': 'franka_thales_msgs'}, output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('objects', default_value='ball'),
        DeclareLaunchArgument('trials', default_value='1'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('detect_s', default_value='0.033'),     # the YOLO of object_in_hand at the D405 rate
        DeclareLaunchArgument('detect_lag_s', default_value='0.02'),
        DeclareLaunchArgument('sway_m', default_value='0.0015'), DeclareLaunchArgument('sway_hz', default_value='0.5'),
        DeclareLaunchArgument('viewer', default_value='false'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '87')),   # DOMINIO of simula.py (twins side by side)
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        # lockstep: every Python process patched by lockstep_site/sitecustomize.py; LOCKSTEP_PROCS = the participant processes
        SetEnvironmentVariable('PYTHONPATH', os.path.join(HERE, 'lockstep_site') + ':' + os.environ.get('PYTHONPATH', '')),
        SetEnvironmentVariable('LOCKSTEP_PROCS', str(int(os.environ.get('LOCKSTEP_PROCS', '5'))
                                                       + (os.environ.get('GRASP_SIM_FAKE_HAND') == '1'))),   # 21/12: + the fake hand
        SetEnvironmentVariable('CUBLAS_WORKSPACE_CONFIG', ':4096:8'), SetEnvironmentVariable('PYTHONHASHSEED', '0'),
        # world
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'mujoco_world.py'), '--ros-args', '-p', 'use_sim_time:=true',
                            '-p', ['viewer:=', arg('viewer')]],
                       additional_env={'MUJOCO_GL': 'egl', 'LOCKSTEP_ROLE': 'master', 'GRASP_SIM_RENDER': 'inline', 'GRASP_SIM_STATE_PROC': '0'},
                       output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(XACRO), value_type=str), **sim_time}],
             remappings=[('joint_states', '/NS_1/joint_states'), ('/tf', '/tf_rsp_lockstep'), ('tf', '/tf_rsp_lockstep')]),
        # perception: the tracker's stages on the simulated raw tracker
        Node(package='franka_thales_experiments', executable='hand_tracker', output='screen',   # no name=: it would rename the distance stage (a 2nd node) too
             arguments=['--raw-input', '/handover/hand_tracking_raw'], parameters=[hand_yaml, sim_time]),
        # the grasp pose
        *([ExecuteProcess(cmd=['python3', THALES + 'grasp_pose_rl.py', 'pose', '--ros-args', '-p', 'use_sim_time:=true',
                               *os.environ.get('POSE_ARGS', '').split()], output='screen')]
          if os.environ.get('GRASP_SIM_NO_D405') != '1' else
          # 21/12: GRASP_SIM_NO_D405=1, the FR3 without its D405 (the lab of 22/12): grasps on the D455 object, the D405 says nothing
          [ExecuteProcess(cmd=['python3', THALES + 'd455_grasp_finto.py', '--ros-args', '-p', 'use_sim_time:=true'], output='screen')]),
        # 21/12: GRASP_SIM_FAKE_HAND=1, the brain's gripper is scripts/fake_franka_hand.py (the twin's hand stays open; with
        # BRAIN_ARGS -p hand_service:=/fake_hand/set_gripper -p hand_joint_states_topic:=/handover/fake_hand/joint_states)
        *([ExecuteProcess(cmd=['python3', THALES + 'fake_franka_hand.py', '--ros-args', '-p', 'use_sim_time:=true',
                               '-p', 'service:=/fake_hand/set_gripper', '-p', 'joint_topic:=/handover/fake_hand/joint_states',
                               '-p', 'empty_on_home:=true'],
                          output='screen')] if os.environ.get('GRASP_SIM_FAKE_HAND') == '1' else []),
        # brain and planner
        Node(package='franka_thales_experiments', executable='handover_manager', output='screen',
             parameters=[{**sim_time, 'enabled': True, 'grasp_enabled': True}], arguments=ros_args('BRAIN_ARGS')),
        Node(package='franka_thales_experiments', executable='ruckig_follower', output='screen', parameters=[sim_time],
             arguments=ros_args('FOLLOWER_ARGS')),
        scenario,
        RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown(reason='trials done'))])),
    ])
