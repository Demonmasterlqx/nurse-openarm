// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "openarm_mit_controller/mit_controller_parameters.hpp"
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

TEST(MitController, RejectInvalidReadOnlyEffortParametersAtStartup) {
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  const std::vector<std::string> joints{"j1", "j2", "j3", "j4", "j5", "j6", "j7"};
  auto rejects = [&](const char* name, std::vector<double> values) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{"joints", joints}, {"tip_link", "tool"}, {name, values}});
    auto node = std::make_shared<rclcpp::Node>("friction_parameters", options);
    EXPECT_THROW(openarm_mit_controller::ParamListener{node},
                 rclcpp::exceptions::InvalidParameterValueException) << name;
  };
  rejects("max_feedforward_effort", std::vector<double>(7, std::numeric_limits<double>::infinity()));
  rejects("friction.breakaway", std::vector<double>(6, 0.0));
  rejects("friction.breakaway", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.1});
  rejects("friction.breakaway", std::vector<double>(7, std::numeric_limits<double>::quiet_NaN()));
  rejects("friction.static_error", std::vector<double>(6, 0.005));
  rejects("friction.static_error", {0.005, 0.005, 0.005, 0.005, 0.005, 0.005, 0.0});
  rejects("friction.static_error", std::vector<double>(7, std::numeric_limits<double>::infinity()));
}
