"""Hand-eye calibration of the D405 on the flange, with the AprilTag still on the table (5/11/2026).

The robot driver must already be started and active (pose.launch.py mode:=hardware), the robot in
a pose where the D405 sees the tag. Starts the D405 (if not already started) and the
handeye_calibration_d405 node; writes config/d405_extrinsics.yaml if the test error is under 10 mm.
  ros2 launch franka_thales_experiments handeye_d405.launch.py
  ros2 launch franka_thales_experiments handeye_d405.launch.py offset_m:=0.08 max_travel_m:=0.15
  ros2 launch franka_thales_experiments handeye_d405.launch.py dataset:=/ws/experiment_logs/handeye/handeye_d405_<data>.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    camera = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py")),
        launch_arguments={"camera_namespace": "d405", "camera_name": "d405", "device_type": "d405",
                          "enable_depth": "false", "enable_infra1": "false", "enable_infra2": "false",
                          "depth_module.color_profile": "1280,720,30"}.items())],
        scoped=True, forwarding=False, condition=IfCondition(arg("camera")))
    calibration = Node(
        package="franka_thales_experiments", executable="handeye_calibration_d405", output="screen",
        parameters=[{
            "image_topic": "/d405/d405/color/image_raw",
            "camera_info_topic": "/d405/d405/color/camera_info",
            "tag_id": ParameterValue(arg("tag_id"), value_type=int),
            "tag_size": ParameterValue(arg("tag_size"), value_type=float),
            "num_samples": ParameterValue(arg("num_samples"), value_type=int),
            "max_attempts": ParameterValue(arg("max_attempts"), value_type=int),
            "max_speed": ParameterValue(arg("max_speed"), value_type=float),
            "offset_m": ParameterValue(arg("offset_m"), value_type=float),
            "z_bias_m": ParameterValue(arg("z_bias_m"), value_type=float),
            "max_travel_m": ParameterValue(arg("max_travel_m"), value_type=float),
            "roll_deg": ParameterValue(arg("roll_deg"), value_type=float),
            "max_joint_delta": ParameterValue(arg("max_joint_delta"), value_type=float),
            "dataset": arg("dataset"),
            # at 0.2-0.4 m the tag depth is good: tighter thresholds than the D455 at 1.4 m
            "max_sem_depth_mm": 2.0,
        }],
    )
    view = Node(package="rqt_image_view", executable="rqt_image_view",
                arguments=["/handeye_calibration/image_overlay"], condition=IfCondition(arg("view")), output="log")
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", description="starts the D405 (false: already started)"),
        DeclareLaunchArgument("tag_id", default_value="0"),
        DeclareLaunchArgument("tag_size", default_value="0.0885", description="side of the black square [m]"),
        DeclareLaunchArgument("num_samples", default_value="20"),
        DeclareLaunchArgument("max_attempts", default_value="50"),
        DeclareLaunchArgument("max_speed", default_value="0.2", description="peak joint speed [rad/s]"),
        DeclareLaunchArgument("offset_m", default_value="0.10",
                              description="maximum camera displacement from the start per pose [m]"),
        DeclareLaunchArgument("max_travel_m", default_value="0.20",
                              description="the flange stays in this sphere around the start [m]"),
        DeclareLaunchArgument("z_bias_m", default_value="0.0", description="poses moved up [m]"),
        DeclareLaunchArgument("roll_deg", default_value="25.0"),
        DeclareLaunchArgument("max_joint_delta", default_value="0.6", description="[rad] from the start"),
        DeclareLaunchArgument("dataset", default_value=""),
        DeclareLaunchArgument("view", default_value="true"),
        camera,
        calibration,
        view,
        RegisterEventHandler(OnProcessExit(target_action=calibration,
                                           on_exit=[EmitEvent(event=Shutdown(reason="calibrazione finita"))])),
    ])
