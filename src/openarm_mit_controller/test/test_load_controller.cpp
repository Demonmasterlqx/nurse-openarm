// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rcpputils/scope_exit.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

TEST(MitController, LoadPluginAndRejectMismatchedChain) {
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  const std::string urdf = std::string(ros2_control_test_assets::urdf_head) +
                           R"(
    <ros2_control name="mock_arm" type="system">
      <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
      <joint name="joint1"><state_interface name="position"/></joint>
    </ros2_control>)" + ros2_control_test_assets::urdf_tail;
  controller_manager::ControllerManager manager(executor, urdf, true,
                                                "test_controller_manager");
  manager.set_parameter(
      {"left_mit_controller.node_options_args",
       std::vector<std::string>{
           "--ros-args", "-p", "root_link:=base_link", "-p",
           "tip_link:=tool_link", "-p",
           "joints:=[joint1,joint2,joint3,joint4,joint5,joint6,joint7]"}});
  manager.set_parameter(
      {"left_mit_controller.type", "openarm_mit_controller/MitController"});
  const auto controller = manager.load_controller("left_mit_controller");
  ASSERT_NE(controller, nullptr);
  EXPECT_FALSE(controller->get_node()
                   ->set_parameter({"stiffness", std::vector<double>{1.0, 2.0}})
                   .successful);
  // The two-axis base_link to tool_link chain cannot supply seven dynamics
  // outputs.
  EXPECT_EQ(manager.configure_controller("left_mit_controller"),
            controller_interface::return_type::ERROR);
}
