"""Hand-eye calibration of the D455 camera (fixed) with the AprilTag on the flange.

One command: starts the real robot and activates it (iisy.launch.py), the RealSense, the calibration
node and a window with the image and the detected tag. The node waits for the robot active
(up to ready_timeout, 60 s) and starts. The robot must already be in a pose where the camera sees
the tag well (it stays there between runs, braked): the calibration poses are around
that one.
  ros2 launch franka_thales_experiments handeye_calibration.launch.py
  ros2 launch franka_thales_experiments handeye_calibration.launch.py tag_size:=0.0885 num_samples:=30
  ros2 launch franka_thales_experiments handeye_calibration.launch.py robot:=false   # the robot already started
  ros2 launch franka_thales_experiments handeye_calibration.launch.py robot:=false \\
    dataset:=/ros2_ws/src/experiment_logs/handeye/handeye_<data>.yaml      # solves without moving the robot

Writes franka_thales_experiments/config/camera_extrinsics.yaml (base →
camera_color_optical_frame) if the error on the test set is under 10 mm. At the end the launch
closes by itself, the robot included. The full procedure is in the README (section 5).
"""

import os
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from typing import List

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CAMERA_INFO = "/camera/camera/color/camera_info"


def include(package, launch_file, arguments):
    """An include that sees only arguments (rs_launch.py warns about every extra launch
    configuration)."""
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(package), "launch", launch_file)),
        launch_arguments=arguments.items())], scoped=True, forwarding=False)


def camera_running(timeout=2.0):
    """True if someone already publishes the RealSense images (rs_launch.py started by hand)."""
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node("handeye_camera_check", context=context)
    try:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if node.count_publishers(CAMERA_INFO) > 0:
                return True
            time.sleep(0.2)
        return False
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    actions = []
    if arg("robot") == "true":
        if arg("mode") not in ("hardware", "mock"):
            raise RuntimeError(f"mode must be hardware or mock, not '{arg('mode')}'")
        actions.append(include("franka_thales_experiments", "fr3_robot.launch.py", {
            "controller": "trajectory",
            "robot_ip": arg("robot_ip"),
            "use_fake_hardware": "true" if arg("mode") == "mock" else "false",
            "load_gripper": arg("load_gripper"),   # 22/12/2026: false with the Franka Hand dismounted
        }))
    mode = arg("camera")
    if mode not in ("auto", "true", "false"):
        raise RuntimeError(f"camera must be auto, true or false, not '{mode}'")
    if mode == "false":
        actions.append(LogInfo(msg="camera:=false: using the RealSense already started"))
    elif mode == "auto" and camera_running():
        actions.append(LogInfo(msg=f"RealSense already started ({CAMERA_INFO} published): using it"))
    else:
        actions += [
            LogInfo(msg="Avvio la RealSense"),
            include("realsense2_camera", "rs_launch.py", {
                # 18/11 lab: with the D405 plugged in too, rs_launch.py without a serial opened the D405
                "serial_no": arg("camera_serial"),
                "rgb_camera.color_profile": "1280,720,30",
                "enable_depth": "false",
                "enable_infra1": "false",
                "enable_infra2": "false",
            }),
        ]
    return actions


def generate_launch_description():
    arg = LaunchConfiguration
    calibration = Node(
        package="franka_thales_experiments",
        executable="handeye_calibration",
        output="screen",
        parameters=[{
            "tag_id": arg("tag_id"),
            "tag_size": arg("tag_size"),
            "num_samples": arg("num_samples"),
            "dataset": arg("dataset"),
            # 5/11/2026: half-width per joint [rad] and speed, from the command line (e.g. 0 on joints
            # 5 and 6 with a tag mounted provisionally)
            "joint_ranges": ParameterValue(arg("joint_ranges"), value_type=List[float]),
            "max_speed": ParameterValue(arg("max_speed"), value_type=float),
            "max_attempts": ParameterValue(arg("max_attempts"), value_type=int),
            "min_flange_z_m": ParameterValue(arg("min_flange_z_m"), value_type=float),
        }],
    )
    view = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        arguments=["/handeye_calibration/image_overlay"],
        condition=IfCondition(arg("view")),
        output="log",
    )
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="true",
                              description="starts and activates the robot (false: already started)"),
        DeclareLaunchArgument("mode", default_value="hardware",
                              description="robot:=true: hardware or mock (a test without the robot)"),
        DeclareLaunchArgument("robot_ip", default_value="192.168.1.10"),
        DeclareLaunchArgument("load_gripper", default_value="true", description="false: no Franka Hand mounted"),
        DeclareLaunchArgument("tag_size", default_value="0.0885",
                              description="side of the tag's black square [m]"),
        DeclareLaunchArgument("tag_id", default_value="0"),
        DeclareLaunchArgument("num_samples", default_value="25"),
        DeclareLaunchArgument("joint_ranges", default_value="[0.30, 0.15, 0.15, 0.20, 0.60, 0.40, 0.90]",
                              description="half-width around the start per joint [rad]"),
        DeclareLaunchArgument("max_speed", default_value="0.3", description="peak joint speed [rad/s]"),
        DeclareLaunchArgument("max_attempts", default_value="60"),
        DeclareLaunchArgument("min_flange_z_m", default_value="0.30",
                              description="lowest flange height [m]: the Franka Hand reaches 21 cm below it"),
        DeclareLaunchArgument("dataset", default_value="",
                              description="file of an earlier acquisition: solves "
                              "without moving the robot"),
        DeclareLaunchArgument("camera", default_value="auto",
                              description="auto: starts the RealSense only if not already started; "
                              "true: always; false: never"),
        DeclareLaunchArgument("camera_serial", default_value="_318122300288",
                              description="serial of the camera to calibrate (default: the D455 of the FR3 lab)"),
        DeclareLaunchArgument("view", default_value="true",
                              description="opens rqt_image_view on the image with the detected tag"),
        OpaqueFunction(function=setup),
        calibration,
        view,
        RegisterEventHandler(OnProcessExit(target_action=calibration,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
