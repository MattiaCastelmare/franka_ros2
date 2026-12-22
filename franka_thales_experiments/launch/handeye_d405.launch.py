"""Hand-eye calibration of the D405 on the flange, with the AprilTag still on the table (5/11/2026).

The robot driver must already be started (fr3_robot.launch.py controller:=trajectory), the robot in
a pose where the D405 sees the tag, the flange at least 30 cm over the table. Starts the D405 (if not already started) and the
handeye_calibration_d405 node; writes config/d405_extrinsics.yaml if the test error is under 10 mm.
  ros2 launch franka_thales_experiments handeye_d405.launch.py
  ros2 launch franka_thales_experiments handeye_d405.launch.py offset_m:=0.08 max_travel_m:=0.15
  ros2 launch franka_thales_experiments handeye_d405.launch.py dataset:=/ros2_ws/src/experiment_logs/handeye/handeye_d405_<data>.yaml
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_camera(context):
    a = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    if a("camera") != "true":
        return []
    args = {"camera_namespace": "d405", "camera_name": "d405", "serial_no": a("camera_serial"),
            "enable_depth": "false", "enable_infra1": "false", "enable_infra2": "false",
            "depth_module.color_profile": "1280,720,30"}
    if a("exposure") != "auto":
        # FR3 lab: with auto exposure the tag on the white desk was never detected, with 6000 always
        # (franka_experiments handeye_eye_in_hand_calibration.launch.py)
        with tempfile.NamedTemporaryFile("w", prefix="handeye_d405_", suffix=".yaml", delete=False) as f:
            yaml.safe_dump({"depth_module.enable_auto_exposure": False, "depth_module.exposure": int(a("exposure")),
                            "depth_module.gain": int(a("gain"))}, f)
        args["config_file"] = f.name
    return [GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py")),
        launch_arguments=args.items())], scoped=True, forwarding=False)]


def generate_launch_description():
    arg = LaunchConfiguration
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
            "frozen_joints": ParameterValue(arg("frozen_joints"), value_type=None),
            "free_joint_range": ParameterValue(arg("free_joint_range"), value_type=float),
            "max_tag_off_axis_deg": ParameterValue(arg("max_tag_off_axis_deg"), value_type=float),
            "dataset": arg("dataset"),
            "min_flange_z_m": ParameterValue(arg("min_flange_z_m"), value_type=float),
            # at 0.2-0.4 m the tag depth is good: tighter thresholds than the D455 at 1.4 m
            "max_sem_depth_mm": 2.0,
        }],
    )
    view = Node(package="rqt_image_view", executable="rqt_image_view",
                arguments=["/handeye_calibration/image_overlay"], condition=IfCondition(arg("view")), output="log")
    return LaunchDescription([
        DeclareLaunchArgument("camera", default_value="true", description="starts the D405 (false: already started)"),
        DeclareLaunchArgument("camera_serial", default_value="_126122270738", description="the D405 of the FR3 lab"),
        DeclareLaunchArgument("exposure", default_value="6000", description="manual exposure, or auto"),
        DeclareLaunchArgument("gain", default_value="16", description="with manual exposure"),
        DeclareLaunchArgument("min_flange_z_m", default_value="0.25",
                              description="lowest flange height [m]: the Franka Hand reaches 21 cm below it"),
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
        DeclareLaunchArgument("frozen_joints", default_value="[0]",
                              description="22/12/2026: joints (1-7) never moved, e.g. [6, 7]; [0] = none"),
        DeclareLaunchArgument("free_joint_range", default_value="0.25", description="[rad] with frozen_joints"),
        DeclareLaunchArgument("max_tag_off_axis_deg", default_value="20.0", description="with frozen_joints"),
        DeclareLaunchArgument("dataset", default_value=""),
        DeclareLaunchArgument("view", default_value="true"),
        OpaqueFunction(function=start_camera),
        calibration,
        view,
        RegisterEventHandler(OnProcessExit(target_action=calibration,
                                           on_exit=[EmitEvent(event=Shutdown(reason="calibrazione finita"))])),
    ])
