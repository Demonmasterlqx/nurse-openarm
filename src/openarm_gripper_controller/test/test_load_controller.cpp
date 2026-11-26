// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "rcpputils/scope_exit.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

TEST(GripperController, LoadsPlugin) {
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  const std::string urdf = std::string(ros2_control_test_assets::urdf_head) +
                           R"(<ros2_control name="mock" type="system">
        <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
        <joint name="joint1"><command_interface name="position"/><command_interface name="kp"/>
          <command_interface name="kd"/><state_interface name="position"/></joint>
      </ros2_control>)" + ros2_control_test_assets::urdf_tail;
  controller_manager::ControllerManager manager(executor, urdf, true,
                                                "test_controller_manager");
  manager.set_parameter(
      {"gripper.type", "openarm_gripper_controller/GripperController"});
  manager.set_parameter(
      {"gripper.node_options_args",
       std::vector<std::string>{
           "--ros-args", "-p", "joint:=joint1", "-p", "max_velocity:=1.0", "-p",
           "max_position_error:=0.1", "-p", "goal_tolerance:=0.01", "-p",
           "stall_velocity_threshold:=0.01", "-p", "stall_timeout:=0.2"}});
  ASSERT_NE(manager.load_controller("gripper"), nullptr);
  EXPECT_EQ(manager.configure_controller("gripper"),
            controller_interface::return_type::OK);
}
