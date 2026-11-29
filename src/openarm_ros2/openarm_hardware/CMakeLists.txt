# Copyright 2025 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.22)
project(openarm_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(openarm_control_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Find openarm_can library
find_package(OpenArmCAN REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/motor_feedback.cpp
  src/openarm_simple_hardware.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME}
  Boost::headers
  OpenArmCAN::openarm_can
)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  openarm_control_msgs
  std_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface openarm_hardware.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
  )

install(DIRECTORY include/
DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(
  include
)

ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  Boost
  hardware_interface
  openarm_control_msgs
  std_msgs
  OpenArmCAN
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motor_feedback test/test_motor_feedback.cpp)
  target_include_directories(test_motor_feedback PRIVATE include)
  target_link_libraries(test_motor_feedback ${PROJECT_NAME} OpenArmCAN::openarm_can)
  ament_add_test(downstream_package_config GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${CMAKE_CTEST_COMMAND} --build-and-test ${CMAKE_CURRENT_SOURCE_DIR}/test/downstream
            ${CMAKE_CURRENT_BINARY_DIR}/test_downstream --build-generator "${CMAKE_GENERATOR}"
            --build-noclean --build-options
            -Dopenarm_hardware_DIR=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/cmake
            --test-command consumer
    TIMEOUT 180)
endif()

ament_package()
