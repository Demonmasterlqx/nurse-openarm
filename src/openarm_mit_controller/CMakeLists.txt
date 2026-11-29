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
find_package(urdfdom REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(openarm_control_msgs REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

# The generator copies its custom validator header at configure time.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS src/friction_validators.hpp)
generate_parameter_library(mit_controller_parameters src/mit_controller_parameters.yaml
  src/friction_validators.hpp)
add_library(${PROJECT_NAME} SHARED src/mit_controller.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE mit_controller_parameters urdfdom::urdfdom_model
  kdl_parser::kdl_parser ${orocos_kdl_LIBRARIES} Eigen3::Eigen ${lifecycle_msgs_TARGETS}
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
  find_package(openarm_description REQUIRED)
  find_program(XACRO xacro REQUIRED)
  ament_add_gtest(test_feedforward test/test_feedforward.cpp)
  target_include_directories(test_feedforward PRIVATE src)
  target_link_libraries(test_feedforward Eigen3::Eigen ${orocos_kdl_LIBRARIES})
  ament_add_gtest(test_load_controller test/test_load_controller.cpp)
  target_link_libraries(test_load_controller mit_controller_parameters controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets)

  foreach(version v1 v2)
    set(test_${version}_urdf "${CMAKE_CURRENT_BINARY_DIR}/test_${version}_bimanual.urdf")
    add_custom_target(test_${version}_urdf
      COMMAND ${XACRO} "${openarm_description_DIR}/../urdf/openarm.urdf.xacro"
        robot_preset:=${version}/default_bimanual ros2_control:=true use_fake_hardware:=true
        -o "${test_${version}_urdf}"
      BYPRODUCTS "${test_${version}_urdf}" VERBATIM)
  endforeach()
  add_executable(measure_controller_manager test/measure_controller_manager.cpp)
  target_compile_definitions(measure_controller_manager PRIVATE TEST_URDF="${test_v2_urdf}")
  target_link_libraries(measure_controller_manager controller_manager::controller_manager rcpputils::rcpputils)
  add_dependencies(measure_controller_manager test_v2_urdf)
  ament_add_gtest(test_realtime_allocations test/test_realtime_allocations.cpp)
  target_include_directories(test_realtime_allocations PRIVATE src)
  target_compile_definitions(test_realtime_allocations PRIVATE TEST_URDF="${test_v2_urdf}"
    TEST_V1_URDF="${test_v1_urdf}")
  target_link_libraries(test_realtime_allocations urdfdom::urdfdom_model kdl_parser::kdl_parser ${orocos_kdl_LIBRARIES} Eigen3::Eigen
    controller_interface::controller_interface hardware_interface::hardware_interface
    pluginlib::pluginlib rclcpp::rclcpp rcpputils::rcpputils ${lifecycle_msgs_TARGETS}
    ${control_msgs_TARGETS} ${openarm_control_msgs_TARGETS} ${trajectory_msgs_TARGETS})
  add_dependencies(test_realtime_allocations test_v1_urdf test_v2_urdf ${PROJECT_NAME})
endif()

ament_package()
