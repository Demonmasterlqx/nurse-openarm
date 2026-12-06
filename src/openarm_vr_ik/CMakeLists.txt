# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.22)
project(openarm_vr_ik NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
get_filename_component(VR_PYTHON "${PROJECT_SOURCE_DIR}/../../vr_teleop/.venv/bin/python3" ABSOLUTE)
foreach(node ik_node scripted_target)
  configure_file(node.in ${node} @ONLY)
  install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/${node} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY config launch models DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES LICENSE.OpenArm DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(vr_ik test PYTHON_EXECUTABLE "${VR_PYTHON}" ENV OPENBLAS_NUM_THREADS=1)
  enable_language(CXX)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(joint_trajectory_controller REQUIRED)
  ament_add_gtest(test_jtc_stream test/test_jtc_stream.cpp)
  target_link_libraries(test_jtc_stream joint_trajectory_controller::joint_trajectory_controller)
endif()
ament_package()
