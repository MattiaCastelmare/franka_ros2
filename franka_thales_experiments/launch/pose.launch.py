"""Starts the robot, activates it and takes it to a named pose of config/poses.yaml.

  ros2 launch franka_thales_experiments pose.launch.py                         # mock, pose home
  ros2 launch franka_thales_experiments pose.launch.py pose:=work mode:=hardware
  ros2 launch franka_thales_experiments pose.launch.py pose:=candle mode:=gazebo

It is iisy.launch.py (with the joint_trajectory_controller and the automatic activation) plus the
pose_server with goto:=<pose>: as soon as the robot is active it goes there in three phases (arm, base, wrist;
see pose_server). Then it stays up: other poses with the /pose_server/move_to_pose action, Ctrl+C
to close (the real robot stops where it is, with the brakes).
The other arguments of iisy.launch.py (client_ip, qos, rviz, ...) are passed as they are.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration("mode")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("kuka_thales_bringup"), "launch", "iisy.launch.py")),
        launch_arguments={"mode": mode, "controller": "trajectory"}.items(),
    )
    pose_server = Node(
        package="franka_thales_experiments",
        executable="pose_server",
        output="screen",
        parameters=[{
            "poses_file": os.path.join(get_package_share_directory("franka_thales_experiments"),
                                       "config", "poses.yaml"),
            "goto": LaunchConfiguration("pose"),
            # 20/11: sim_clock:=true on /clock (lab_voice BAG_RATE replays)
            "use_sim_time": PythonExpression(["'", mode, "' == 'gazebo' or '", LaunchConfiguration("sim_clock"), "' == 'true'"]),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("sim_clock", default_value="false"),
        DeclareLaunchArgument("pose", default_value="home",
                              description="pose of franka_thales_experiments/config/poses.yaml "
                              "(home, work, candle); empty: no motion"),
        DeclareLaunchArgument("mode", default_value="mock",
                              description="mock, gazebo o hardware (come iisy.launch.py)"),
        robot,
        pose_server,
    ])
