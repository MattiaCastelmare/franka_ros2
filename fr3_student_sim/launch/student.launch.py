"""Gazebo FR3 + effort controller + virtual wall + the student's controller.

    ros2 launch fr3_student_sim student.launch.py                       # posture baseline
    ros2 launch fr3_student_sim student.launch.py controller:=optimized_full_online_qp_circular.py real_time_factor:=0.20
    ros2 launch fr3_student_sim student.launch.py wall:=false duration:=10 gui:=false

``controller`` selects baseline.py, baseline_perp.py,
optimized_full_online_qp_perp.py, optimized_full_online_qp_circular.py
or an absolute custom Python file. When a run ends (duration, ``done``, safety
stop) the log is saved in ``log_dir`` and everything shuts down.
"""
import math
import os
import tempfile

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from fr3_sim.controllers.loading import default_task_config, resolve_controller_path
from fr3_sim.methods.circle_reference import CircleReference
from fr3_sim.simulation.circular_experiment import resolve_circular_experiment

PKG = 'fr3_student_sim'
QUIET = {'stdout': 'log', 'stderr': 'log'}     # helper processes: ~/.ros/log only

ARGS = {
    'controller': ('baseline.py', 'baseline.py, baseline_perp.py, '
                                  'optimized_full_online_qp_perp.py, optimized_full_online_qp_circular.py '
                                  'or an absolute Python file; '
                                  '"none" = only the robot, commanded from the terminal'),
    'task_config': ('', 'Task YAML passed to the controller as self.params '
                        '(empty = matching controller YAML)'),
    'circle_experiment': ('', 'Circular experiment: normal or singular (empty = task YAML)'),
    'wall_config': ('', 'Wall YAML (empty = config/wall.yaml)'),
    'wall': ('true', 'Enable the virtual wall'),
    'observer': ('true', 'Enable the momentum observer and log collision detections'),
    'observer_config': ('', 'Observer gain and residual thresholds YAML '
                            '(empty = config/observer.yaml)'),
    'stop_at_detachment': ('false', 'End the run when the tool first leaves the wall'),
    'duration': ('', '[s] maximum run length after settling; empty = circular reference duration, otherwise 20'),
    'control_rate': ('1000.0', '[Hz] how often Controller.update is called (<= 1000)'),
    'gui': ('true', 'Open the Gazebo window'),
    'log_dir': ('', 'Where the .npz logs go (empty = runs/ in the fr3_student_sim source folder)'),
    'run_name': ('', 'Prefix of the log file (empty = controller name)'),
    'real_time_factor': ('0.20', 'Requested simulation speed relative to wall clock'),
    # realism (all off by default: the plant is then exactly the students' model)
    'joint_friction': ('false', "Keep franka_description's joint friction/damping in Gazebo "
                                '(the model does not know it: ~0.3 N m unmodelled torque)'),
    'mass_error': ('0.0', 'Scale each link mass/inertia IN GAZEBO by a random factor in '
                          '[1-e, 1+e]; the model keeps the nominal values (e.g. 0.05)'),
    'noise_q': ('0.0', '[rad] std of Gaussian noise on the q the controller sees'),
    'noise_dq': ('0.0', '[rad/s] std of Gaussian noise on the dq the controller sees'),
    'seed': ('0', 'Random seed for mass_error and the noise'),
    'partition': ('', 'IGN_PARTITION (to run several simulations side by side)'),
}

WORLD = """<?xml version="1.0"?>
<sdf version="1.8">
  <world name="student_world">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>{rtf}</real_time_factor>
      <real_time_update_rate>{rate}</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.88 0.92 1</background></scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>
      </link>
    </model>
{wall}  </world>
</sdf>
"""

WALL = """    <model name="virtual_wall">
      <static>true</static>
      <pose>{x} {y} {z} {r} {p} {yaw}</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>0.01 0.5 0.5</size></box></geometry>
          <material><ambient>0.25 0.25 0.28 1</ambient><diffuse>0.25 0.25 0.28 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular></material></visual>
      </link>
    </model>
"""


def _quiet_process(cmd, log_path, name):
    """``cmd`` with its output in ``log_path``, stopped cleanly: the Franka Gazebo
    plugin aborts at every shutdown (upstream bug), see quiet_process.py."""
    return ExecuteProcess(cmd=['python3', '-m', 'fr3_sim.simulation.quiet_process', log_path] + cmd,
                          name=name, output='log')


def _wall_sdf(wall: dict) -> str:
    """A thin visual-only box whose local -x face lies on the wall plane (no collision:
    the force comes from the virtual wall model in the runner)."""
    n = np.asarray(wall['normal'], float)
    n /= np.linalg.norm(n)
    x = -n                                   # box x axis points into the wall
    up = np.array([0.0, 0.0, 1.0]) if abs(x[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    y = np.cross(up, x)
    y /= np.linalg.norm(y)
    z = np.cross(x, y)
    R = np.column_stack([x, y, z])
    roll = math.atan2(R[2, 1], R[2, 2])
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    yaw = math.atan2(R[1, 0], R[0, 0])
    c = np.asarray(wall['point'], float) + 0.005 * x
    return WALL.format(x=c[0], y=c[1], z=c[2], r=roll, p=pitch, yaw=yaw)


def _launch(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    on = lambda k: a[k].lower() in ('1', 'true', 'yes')  # noqa: E731
    share = get_package_share_directory(PKG)
    from fr3_sim.simulation.paths import runs_dir
    from fr3_sim.simulation.robot_description import build_urdf, process_xacro

    controller = a['controller']
    sim_only = controller.lower() == 'none'
    if not sim_only:
        controller = resolve_controller_path(controller)
    default_task = default_task_config(controller)
    task_cfg = a['task_config'] or os.path.join(share, 'config', default_task)
    wall_cfg = a['wall_config'] or os.path.join(share, 'config', 'wall.yaml')
    observer_cfg = a['observer_config'] or os.path.join(share, 'config', 'observer.yaml')
    with open(task_cfg) as f:
        task = yaml.safe_load(f) or {}
    with open(wall_cfg) as f:
        wall = yaml.safe_load(f) or {}
    if a['circle_experiment'] and os.path.basename(controller) not in (
            'baseline.py', 'optimized_full_online_qp_circular.py'):
        raise ValueError('circle_experiment applies only to the circular controllers')
    task, wall = resolve_circular_experiment(task, wall, experiment=a['circle_experiment'])
    duration = float(a['duration'] or 20.0)
    if not a['duration'] and os.path.basename(controller) in ('baseline.py', 'optimized_full_online_qp_circular.py'):
        circle = task.get('circle', {})
        reference = CircleReference(np.zeros(3), radius=circle.get('radius', 0.04),
                                    period=circle.get('period', 4.0), ramp=circle.get('ramp', 1.0),
                                    laps=circle.get('laps', 2), yaw=circle.get('yaw', 0.0))
        duration = reference.end_time
    q0 = [float(v) for v in task.get('initial_q', [0, -0.785, 0, -2.356, 0, 1.571, 0.785])]

    run_dir = tempfile.mkdtemp(prefix='fr3_student_')
    xacro_xml = process_xacro()
    # Gazebo (and the plugin's gravity compensation) simulate the "real" robot,
    # possibly with mass errors; the students' model gets the nominal URDF.
    urdf = build_urdf(xacro_xml, initial_q=q0, joint_friction=on('joint_friction'),
                      mass_error=float(a['mass_error']), seed=int(a['seed']),
                      param_files=[os.path.join(share, 'config', 'controllers.yaml')])
    urdf_path = os.path.join(run_dir, 'fr3.urdf')
    model_urdf_path = os.path.join(run_dir, 'fr3_nominal.urdf')
    with open(urdf_path, 'w') as f:
        f.write(urdf)
    with open(model_urdf_path, 'w') as f:
        f.write(build_urdf(xacro_xml, initial_q=q0))
    rtf = float(a['real_time_factor'])
    world_path = os.path.join(run_dir, 'world.sdf')
    with open(world_path, 'w') as f:
        f.write(WORLD.format(rtf=rtf, rate=1000.0 * rtf,
                             wall=_wall_sdf(wall) if on('wall') else ''))

    desc_parent = os.path.dirname(get_package_share_directory('franka_description'))
    resource = ':'.join(filter(None, [desc_parent, os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    plugins = ':'.join(filter(None, [os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH'),
                                     os.environ.get('LD_LIBRARY_PATH')]))
    env = [SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', resource),
           SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource),
           SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', plugins)]
    if a['partition']:
        env.append(SetEnvironmentVariable('IGN_PARTITION', a['partition']))

    spawner = lambda name: Node(  # noqa: E731
        package='controller_manager', executable='spawner', output=QUIET,
        arguments=[name, '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'])
    spawn_robot = Node(package='ros_gz_sim', executable='create', output=QUIET,
                       arguments=['-file', urdf_path, '-name', 'fr3'])
    jsb, effort = spawner('joint_state_broadcaster'), spawner('fr3_effort_controller')
    runner = Node(
        package=PKG, executable='runner', name='student_runner', output='screen',
        emulate_tty=True,
        # Small 7x7/3x3 kernels benefit from a bounded BLAS pool. Respect
        # explicit user overrides; apply defaults only to the runner process.
        additional_env={key: os.environ.get(key, '1') for key in
                        ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS',
                         'BLIS_NUM_THREADS')},
        parameters=[{'use_sim_time': True, 'urdf_path': model_urdf_path, 'controller': controller,
                     'noise_q': float(a['noise_q']), 'noise_dq': float(a['noise_dq']),
                     'seed': int(a['seed']), 'mass_error': float(a['mass_error']),
                     'joint_friction': on('joint_friction'),
                     'task_config': task_cfg, 'wall_config': wall_cfg,
                     'circle_experiment': a['circle_experiment'],
                     'wall_enabled': on('wall'),
                     'observer_enabled': on('observer'), 'observer_config': observer_cfg,
                     'stop_at_detachment': on('stop_at_detachment'), 'duration': duration,
                     'control_rate': float(a['control_rate']),
                     'real_time_factor': float(a['real_time_factor']),
                     'log_dir': a['log_dir'] or runs_dir(),
                     'run_name': a['run_name']}])

    actions = env + [
        LogInfo(msg=f'[{PKG}] controller={controller}'),
        LogInfo(msg=f'[{PKG}] Gazebo output (if something goes wrong): {run_dir}/gazebo.log'),
        _quiet_process(['ign', 'gazebo', '-s', '-r', '-v', '1', world_path],
                       os.path.join(run_dir, 'gazebo.log'), 'gazebo'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output=QUIET),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output=QUIET, parameters=[{'robot_description': urdf, 'use_sim_time': True}]),
        spawn_robot,
        # robot -> joint_state_broadcaster -> effort controller -> runner -> shutdown
        RegisterEventHandler(OnProcessExit(target_action=spawn_robot, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[effort])),
    ]
    if sim_only:
        # only the robot: torques come from the terminal (ros2 topic pub ...)
        actions.append(RegisterEventHandler(OnProcessExit(target_action=effort, on_exit=[
            LogInfo(msg=f'[{PKG}] robot ready: publish 7 torques on /fr3_effort_controller/commands')])))
    else:
        actions += [
            RegisterEventHandler(OnProcessExit(target_action=effort, on_exit=[runner])),
            RegisterEventHandler(OnProcessExit(target_action=runner, on_exit=[
                EmitEvent(event=Shutdown(reason='run finished'))])),
        ]
    if on('gui'):
        actions.append(_quiet_process(['ign', 'gazebo', '-g', '-v', '1'],
                                      os.path.join(run_dir, 'gazebo_gui.log'), 'gazebo_gui'))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=_launch)])
