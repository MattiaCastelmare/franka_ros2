"""Standalone FR3 joint poses with the trajectory controller. Mock hardware by default."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("franka_thales_experiments")
    mode = LaunchConfiguration("mode")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "fr3_robot.launch.py")),
        launch_arguments={
            "controller": "trajectory",
            "use_fake_hardware": PythonExpression(["'false' if '", mode, "' == 'hardware' else 'true'"]),
        }.items(),
    )
    pose_server = Node(
        package="franka_thales_experiments",
        executable="pose_server",
        output="screen",
        parameters=[{
            "poses_file": os.path.join(share, "config", "poses.yaml"),
            "goto": LaunchConfiguration("pose"),
            "use_sim_time": LaunchConfiguration("sim_clock"),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("sim_clock", default_value="false"),
        DeclareLaunchArgument("pose", default_value="home", description="home, ready, handover or empty for no motion"),
        DeclareLaunchArgument("mode", default_value="mock", choices=["mock", "hardware"]),
        robot,
        pose_server,
    ])
