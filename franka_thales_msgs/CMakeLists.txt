cmake_minimum_required(VERSION 3.8)
project(franka_thales_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EndEffectorState.msg"
  "msg/GraspPose.msg"
  "msg/HandObjectState.msg"
  "msg/HandState.msg"
  "msg/HandTrackingFiltered.msg"
  "msg/HandTrackingRaw.msg"
  "msg/HandoverDistance.msg"
  "msg/HandoverObserver.msg"
  "msg/HumanRobotDistance.msg"
  "msg/LinkDistance.msg"
  "msg/MultiDistance.msg"
  "msg/MultiLinkDistance.msg"
  "action/MoveToPose.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
