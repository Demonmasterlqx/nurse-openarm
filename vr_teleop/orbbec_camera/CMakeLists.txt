# Copyright 2026 linge
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.21)
project(openarm_orbbec_camera LANGUAGES CXX)

find_package(OrbbecSDK REQUIRED HINTS "/usr/local/lib")
find_package(CLI11 REQUIRED)
find_package(Threads REQUIRED)
set(DORA_ROOT "$ENV{HOME}/processing/dora-rs-0.5.0" CACHE PATH "Built dora v0.5.0 checkout")
set(dora_bridge "${DORA_ROOT}/target/cxxbridge/dora-node-api-cxx/install")

add_library(jpeg_output STATIC jpeg_output.cpp "${dora_bridge}/dora-node-api.cc")
target_compile_features(jpeg_output PUBLIC cxx_std_20)
target_include_directories(jpeg_output PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" "${dora_bridge}")
target_link_libraries(jpeg_output PUBLIC "${DORA_ROOT}/target/release/libdora_node_api_cxx.a"
                      Threads::Threads ${CMAKE_DL_LIBS} m)

add_executable(openarm-orbbec-camera camera.cpp)
target_link_libraries(openarm-orbbec-camera PRIVATE jpeg_output ob::OrbbecSDK CLI11::CLI11)

add_executable(fake-jpeg-source tests/fake_jpeg_source.cpp)
target_link_libraries(fake-jpeg-source PRIVATE jpeg_output CLI11::CLI11)
