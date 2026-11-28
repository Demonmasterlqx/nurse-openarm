# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_control_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EndEffectorTarget.msg"
  "srv/SetControlMode.srv"
  "action/ExecuteCareMotion.action"
  "action/ExecuteSkill.action"
  "msg/ControlOwner.msg"
  "msg/MotionManagerState.msg"
  "srv/AcquireControl.srv"
  "srv/ReleaseControl.srv"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
