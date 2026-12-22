"""A lab gesture on the FR3 twin (22/12/2026): the world, the real brain and planner, the recorded hand (gemello/gesto_registrato.py).

  ros2 launch /ros2_ws/src/gemello/gesto_registrato.launch.py bag:=<run>/bag t0:=<s> seconds:=8.5 out:=/tmp/x.npz [mode:=normal t_still:=1.6]
BRAIN_ARGS / FOLLOWER_ARGS as in sim_franka.launch.py; BRAIN_CMD: another program for the brain (comparisons)."""
import importlib.util
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_s = importlib.util.spec_from_file_location('sim_franka', '/ros2_ws/src/gemello/sim_franka.launch.py')
S = importlib.util.module_from_spec(_s)
_s.loader.exec_module(S)


def generate_launch_description():
    sim_time = {'use_sim_time': True}
    names = ('bag', 't0', 'seconds', 'out', 'mode', 't_still', 'target', 'tip', 'facing_deg', 'reach', 'pre', 'wrench', 'human')
    scenario = ExecuteProcess(cmd=['python3', '/ros2_ws/src/gemello/gesto_registrato.py', '--ros-args', '-p', 'use_sim_time:=true',
                                   *[x for n in names for x in ('-p', [f'{n}:=', LaunchConfiguration(n)])]], output='screen')
    brain = (ExecuteProcess(cmd=os.environ['BRAIN_CMD'].split() + ['--ros-args', '-p', 'use_sim_time:=true', *S.ros_args('BRAIN_ARGS')[1:]], output='screen')
             if os.environ.get('BRAIN_CMD') else
             Node(package='franka_thales_experiments', executable='handover_manager', output='screen', parameters=[{**sim_time, 'enabled': False}],
                  arguments=S.ros_args('BRAIN_ARGS')))
    return LaunchDescription([
        *[DeclareLaunchArgument(n, default_value=d) for n, d in zip(names, ('', '0.0', '8.0', '/tmp/gesto.npz', 'recorded', '0.0', '0.5,-0.15,0.05', '0.65,-0.25,0.15', '-999.0', '0.0', 'none', 'none', 'none'))],
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'), SetEnvironmentVariable('OPENBLAS_NUM_THREADS', '1'),
        SetEnvironmentVariable('PYTHONPATH', os.path.join(S.HERE, 'lockstep_site') + ':' + os.environ.get('PYTHONPATH', '')),
        SetEnvironmentVariable('LOCKSTEP_PROCS', str(3 + (os.environ.get('GRASP_SIM_FAKE_HAND') == '1'))), SetEnvironmentVariable('PYTHONHASHSEED', '0'),
        ExecuteProcess(cmd=['python3', os.path.join(S.HERE, 'mujoco_world.py'), '--ros-args', '-p', 'use_sim_time:=true', '-p', 'viewer:=false'],
                       additional_env={'MUJOCO_GL': 'egl', 'LOCKSTEP_ROLE': 'master', 'GRASP_SIM_RENDER': 'inline', 'GRASP_SIM_STATE_PROC': '0'},
                       output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(S.XACRO), value_type=str), **sim_time}],
             remappings=[('joint_states', '/NS_1/joint_states'), ('/tf', '/tf_rsp_lockstep'), ('tf', '/tf_rsp_lockstep')]),
        *([ExecuteProcess(cmd=['python3', S.THALES + 'fake_franka_hand.py', '--ros-args', '-p', 'use_sim_time:=true', '-p', 'service:=/fake_hand/set_gripper',
                               '-p', 'joint_topic:=/handover/fake_hand/joint_states', '-p', 'empty_on_home:=true'], output='screen')]
          if os.environ.get('GRASP_SIM_FAKE_HAND') == '1' else []),
        brain,
        Node(package='franka_thales_experiments', executable='ruckig_follower', output='screen', parameters=[sim_time], arguments=S.ros_args('FOLLOWER_ARGS')),
        scenario,
        RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown(reason='done'))])),
    ])
