// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include "controller_manager/controller_manager.hpp"
#include "rcpputils/scope_exit.hpp"
#include "openarm_gripper_controller/gripper_controller_parameters.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

class GripperInterfaces : public ::testing::TestWithParam<bool> {};

TEST_P(GripperInterfaces, ActivationRequiresEffortCommand) {
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  const std::string urdf = std::string(ros2_control_test_assets::urdf_head) +
                           R"(<ros2_control name="mock" type="system">
        <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
        <joint name="joint1"><command_interface name="position"/><command_interface name="kp"/>
          <command_interface name="kd"/>)" +
                           (GetParam() ? R"(<command_interface name="effort"/>)" : "") +
                           R"(<state_interface name="position"><param name="initial_value">0.0</param></state_interface></joint>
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
  const auto gripper = manager.load_controller("gripper");
  ASSERT_NE(gripper, nullptr);
  ASSERT_EQ(manager.configure_controller("gripper"),
            controller_interface::return_type::OK);
  using namespace std::chrono_literals;
  using State = lifecycle_msgs::msg::State;
  auto change = std::async(std::launch::async, [&] {
    return manager.switch_controller({"gripper"}, {},
        controller_manager_msgs::srv::SwitchController::Request::STRICT,
        false, rclcpp::Duration::from_seconds(3));
  });
  const auto period = rclcpp::Duration::from_seconds(0.001);
  while (change.wait_for(1ms) != std::future_status::ready) {
    const auto now = manager.now();
    manager.read(now, period);
    manager.update(now, period);
    manager.write(now, period);
  }
  EXPECT_EQ(change.get(), GetParam() ? controller_interface::return_type::OK
                                     : controller_interface::return_type::ERROR);
  EXPECT_EQ(gripper->get_lifecycle_id(), GetParam() ? State::PRIMARY_STATE_ACTIVE
                                                    : State::PRIMARY_STATE_INACTIVE);
}

INSTANTIATE_TEST_SUITE_P(MockHardware, GripperInterfaces, ::testing::Bool());

TEST(GripperParameters, RejectsInfiniteCalibrationAtStartup) {
  rclcpp::init(0, nullptr);
  RCPPUTILS_SCOPE_EXIT(rclcpp::shutdown());
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"joint", "finger"}, {"friction_breakaway", std::numeric_limits<double>::infinity()},
      {"max_velocity", 1.0}, {"max_position_error", 0.1}, {"goal_tolerance", 0.001},
      {"stall_velocity_threshold", 0.01}, {"stall_timeout", 0.2}});
  auto node = std::make_shared<rclcpp::Node>("gripper_parameters", options);
  EXPECT_THROW(openarm_gripper_controller::ParamListener{node}, rclcpp::exceptions::InvalidParameterValueException);
}
