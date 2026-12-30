cmake_minimum_required(VERSION 3.8)
project(lolo_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SafetyState.msg"
  "msg/LiftStatus.msg"
  "msg/TeleopCommand.msg"
  "msg/ArucoMarkers.msg"
  "action/SetLiftHeight.action"
  "action/DockPallet.action"
  "action/ChargeDock.action"
  "msg/TaskSpec.msg"
  "msg/MissionStatus.msg"
  "srv/SubmitMission.srv"
  "srv/ControlMission.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
