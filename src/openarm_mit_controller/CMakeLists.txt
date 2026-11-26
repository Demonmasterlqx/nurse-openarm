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
find_package(openarm_control_msgs REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(urdfdom REQUIRED)

set(teleop_src third_party/openarm_teleop/src)
add_library(openarm_dynamics STATIC ${teleop_src}/controller/dynamics.cpp)
set_target_properties(openarm_dynamics PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(openarm_dynamics PUBLIC ${teleop_src})
target_link_libraries(openarm_dynamics PUBLIC Eigen3::Eigen ${orocos_kdl_LIBRARIES}
  kdl_parser::kdl_parser urdfdom::urdfdom_model)

# The generator copies its custom validator header at configure time.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/friction_validators.hpp)
generate_parameter_library(mit_controller_parameters src/mit_controller_parameters.yaml
  src/friction_validators.hpp)
add_library(${PROJECT_NAME} SHARED src/mit_controller.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE openarm_dynamics mit_controller_parameters
  controller_interface::controller_interface hardware_interface::hardware_interface
  pluginlib::pluginlib rclcpp::rclcpp rcpputils::rcpputils realtime_tools::realtime_tools
  ${control_msgs_TARGETS} ${openarm_control_msgs_TARGETS}
  ${std_msgs_TARGETS} ${trajectory_msgs_TARGETS})
pluginlib_export_plugin_description_file(controller_interface mit_controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  find_package(lifecycle_msgs REQUIRED)
  find_package(openarm_description REQUIRED)
  find_program(XACRO xacro REQUIRED)
  ament_add_gtest(test_feedforward test/test_feedforward.cpp)
  target_include_directories(test_feedforward PRIVATE src)
  ament_add_gtest(test_load_controller test/test_load_controller.cpp)
  target_link_libraries(test_load_controller mit_controller_parameters controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets)

  set(test_urdf "${CMAKE_CURRENT_BINARY_DIR}/test_v2_bimanual.urdf")
  add_custom_target(test_v2_urdf
    COMMAND ${XACRO} "${openarm_description_DIR}/../urdf/openarm.urdf.xacro"
      robot_preset:=v2/default_bimanual ros2_control:=true use_fake_hardware:=true
      -o "${test_urdf}"
    BYPRODUCTS "${test_urdf}" VERBATIM)
  ament_add_gtest(test_realtime_allocations test/test_realtime_allocations.cpp)
  target_include_directories(test_realtime_allocations PRIVATE src)
  target_compile_definitions(test_realtime_allocations PRIVATE TEST_URDF="${test_urdf}")
  target_link_libraries(test_realtime_allocations openarm_dynamics
    controller_interface::controller_interface hardware_interface::hardware_interface
    pluginlib::pluginlib rclcpp::rclcpp rcpputils::rcpputils ${lifecycle_msgs_TARGETS}
    ${openarm_control_msgs_TARGETS})
  add_dependencies(test_realtime_allocations test_v2_urdf ${PROJECT_NAME})
endif()

ament_package()
