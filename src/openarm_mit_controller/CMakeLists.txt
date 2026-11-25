# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_mit_controller LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(control_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdfdom REQUIRED)

set(teleop_src third_party/openarm_teleop/src)
add_library(openarm_dynamics STATIC ${teleop_src}/controller/dynamics.cpp)
set_target_properties(openarm_dynamics PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(openarm_dynamics PUBLIC ${teleop_src})
target_link_libraries(openarm_dynamics PUBLIC Eigen3::Eigen ${orocos_kdl_LIBRARIES}
  kdl_parser::kdl_parser urdfdom::urdfdom_model)

generate_parameter_library(mit_controller_parameters src/mit_controller_parameters.yaml)
add_library(${PROJECT_NAME} SHARED src/mit_controller.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE openarm_dynamics mit_controller_parameters
  controller_interface::controller_interface hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rcpputils::rcpputils realtime_tools::realtime_tools
  ${control_msgs_TARGETS} ${trajectory_msgs_TARGETS})
pluginlib_export_plugin_description_file(controller_interface mit_controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  ament_add_gtest(test_feedforward test/test_feedforward.cpp)
  target_include_directories(test_feedforward PRIVATE src)
  ament_add_gtest(test_load_controller test/test_load_controller.cpp)
  target_link_libraries(test_load_controller controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets)
endif()

ament_package()
