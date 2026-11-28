# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_gripper_controller LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(controller_interface REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(urdfdom REQUIRED)

set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/finite_scalar.hpp)
generate_parameter_library(gripper_controller_parameters src/gripper_controller_parameters.yaml src/finite_scalar.hpp)
add_library(${PROJECT_NAME} SHARED src/gripper_controller.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE
  gripper_controller_parameters
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  realtime_tools::realtime_tools
  ${control_msgs_TARGETS}
  ${std_msgs_TARGETS}
  urdfdom::urdfdom_model)
pluginlib_export_plugin_description_file(controller_interface gripper_controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rcpputils REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  ament_add_gtest(test_gripper_control test/test_gripper_control.cpp)
  target_include_directories(test_gripper_control PRIVATE src)
  ament_add_gtest(test_controller test/test_controller.cpp)
  target_link_libraries(test_controller ${CMAKE_DL_LIBS} controller_interface::controller_interface
    hardware_interface::hardware_interface pluginlib::pluginlib rclcpp_action::rclcpp_action
    rcpputils::rcpputils ${control_msgs_TARGETS} ${std_msgs_TARGETS})
  ament_add_gtest(test_load_controller test/test_load_controller.cpp)
  target_link_libraries(test_load_controller gripper_controller_parameters controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets)
endif()

ament_package()
