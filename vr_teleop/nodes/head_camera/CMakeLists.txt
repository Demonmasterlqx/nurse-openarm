# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.21)
project(openarm_orbbec_camera LANGUAGES CXX)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(CLI11 REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavfilter libavutil)
set(DORA_ROOT "$ENV{HOME}/opt/dora-rs-0.5.0" CACHE PATH "Built dora v0.5.0 checkout")
set(dora_bridge "${DORA_ROOT}/target/cxxbridge/dora-node-api-cxx/install")

add_library(image_output STATIC image_output.cpp vaapi_h264.cpp "${dora_bridge}/dora-node-api.cc")
target_compile_features(image_output PUBLIC cxx_std_20)
target_include_directories(image_output PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${dora_bridge}")
target_link_libraries(image_output PUBLIC "${DORA_ROOT}/target/release/libdora_node_api_cxx.a"
                      Threads::Threads ${CMAKE_DL_LIBS} m CLI11::CLI11 PkgConfig::FFMPEG)

add_executable(openarm-ros-camera ros_camera.cpp)
target_link_libraries(openarm-ros-camera PRIVATE image_output rclcpp::rclcpp ${sensor_msgs_TARGETS})

add_executable(fake-jpeg-source tests/fake_jpeg_source.cpp)
target_link_libraries(fake-jpeg-source PRIVATE image_output)
