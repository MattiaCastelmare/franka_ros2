"""The FR3 without its Franka Hand and D405 (21/12/2026): what stands in for them, for scripts/franka_voice.sh NOGRIPPER=1 and the twin.

  ros2 launch /ros2_ws/src/scripts/fr3_virtual_tool.launch.py [fake_grasp:=true] [rviz:=true] [use_sim_time:=false]

  robot_state_publisher (node virtual_tool)  urdf/fr3_virtual_tool.urdf from fr3_link8: the hand, its fingers, the TCP, the D405 and
                                             its support drawn on the robot and moving with it (/virtual_tool/robot_description)
  fake_franka_hand.py                        the gripper service and the finger joints (/handover/fake_hand/joint_states)
  d455_grasp_finto.py (fake_grasp:=true)     grasps on the D455 object and 'nothing' from the D405 (no wrist camera)
  rviz2 (rviz:=true)                         the robot, the virtual tool and the frames (scripts/fr3_virtual_tool.rviz)
The brain needs -p hand_joint_states_topic:=/handover/fake_hand/joint_states (and grasp_stop_short_m > 0 on the real robot)."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.dirname(HERE)


def _setup(context):
    a = lambda k: LaunchConfiguration(k).perform(context)
    sim = a('use_sim_time') == 'true'
    ros = ['--ros-args', '-p', f'use_sim_time:={str(sim).lower()}']
    with open(os.path.join(SRC, 'franka_thales_experiments', 'urdf', 'fr3_virtual_tool.urdf')) as f:
        urdf = f.read()
    ext = os.environ.get('FR3_D405_EXTRINSICS')
    if ext:   # 22/12: the D405 drawn where it is taped, not on the real mount
        import yaml
        from scipy.spatial.transform import Rotation
        with open(ext) as f:
            e = yaml.safe_load(f)
        rpy = Rotation.from_quat([e['rotation'][k] for k in 'xyzw']).as_euler('xyz')
        urdf = urdf.replace('xyz="0.034203 -0.049547 0.061205" rpy="-0.0015959 -0.0064109 0.7588092"', 'xyz="%f %f %f" rpy="%f %f %f"' % (
            *(e['translation'][k] for k in 'xyz'), *rpy))
    out = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='virtual_tool', output='log',
             parameters=[{'robot_description': urdf, 'use_sim_time': sim}],
             remappings=[('joint_states', '/handover/fake_hand/joint_states'), ('robot_description', '/virtual_tool/robot_description')]),
        ExecuteProcess(cmd=['python3', os.path.join(SRC, 'franka_thales_experiments', 'scripts', 'fake_franka_hand.py'), *ros,
                            '-p', f"service:={a('hand_service')}", '-p', 'joint_topic:=/handover/fake_hand/joint_states',
                            '-p', f"closed_width_m:={a('closed_width_m')}"], output='screen'),
    ]
    if a('fake_grasp') == 'true':
        out.append(ExecuteProcess(cmd=['python3', os.path.join(SRC, 'franka_thales_experiments', 'scripts', 'd455_grasp_finto.py'), *ros,
                                       '-p', f"grasp_topic:={a('grasp_topic')}", '-p', f"publish_hold:={a('fake_hold')}"],
                                  output='screen'))
    if a('rviz') == 'true':
        out.append(Node(package='rviz2', executable='rviz2', name='rviz_virtual_tool', output='log',
                        arguments=['-d', os.path.join(HERE, 'fr3_virtual_tool.rviz')], parameters=[{'use_sim_time': sim}]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('hand_service', default_value='/NS_1/gripper_controller/set_gripper'),
        DeclareLaunchArgument('closed_width_m', default_value='0.03', description="the fake hand's closed width (0 = closed on nothing)"),
        DeclareLaunchArgument('fake_grasp', default_value='true', description='grasps on the D455 object (no D405)'),
        DeclareLaunchArgument('fake_hold', default_value='true', description="publish the D405's 'nothing' (false: a D405 is there)"),
        DeclareLaunchArgument('grasp_topic', default_value='/handover/grasp_pose'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
