# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_control_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DriveState.msg"
  "msg/EndEffectorTarget.msg"
  "srv/SetControlMode.srv"
  "srv/SetFaceExpression.srv"
  "action/ExecuteSkill.action"
  "msg/MotionManagerState.msg"
  DEPENDENCIES action_msgs geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
