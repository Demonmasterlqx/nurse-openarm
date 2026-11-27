// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>

#include "control_msgs/action/gripper_command.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "gripper_control.hpp"
#include "openarm_gripper_controller/gripper_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/create_server.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_server_goal_handle.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/float64.hpp"
#include "urdf_parser/urdf_parser.h"

namespace openarm_gripper_controller {
namespace {
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;
using LifecycleState = rclcpp_lifecycle::State;
using Action = control_msgs::action::GripperCommand;
using Goal = rclcpp_action::ServerGoalHandle<Action>;
using RtGoal = realtime_tools::RealtimeServerGoalHandle<Action>;
using State = control_msgs::msg::DynamicJointState;
using Reference = std_msgs::msg::Float64;
constexpr auto individual =
    controller_interface::interface_configuration_type::INDIVIDUAL;

struct Input {
  std::optional<double>
      position;  // Empty after a cancel until RT samples the joint.
  double allowed_error = 0.0;
  std::shared_ptr<RtGoal> action;
  bool running = false;
  bool enabled = false;
  bool new_goal = false;
  double measured_position = 0.0;

  void abort() {
    if (running) {
      action->preallocated_result_->position = measured_position;
      action->setAborted(action->preallocated_result_);
      running = false;
    }
  }
};
using InputBox = realtime_tools::RealtimeThreadSafeBox<Input>;
}  // namespace

class GripperController : public controller_interface::ControllerInterface {
 public:
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const LifecycleState&) override;
  CallbackReturn on_activate(const LifecycleState&) override;
  CallbackReturn on_deactivate(const LifecycleState&) override;
  CallbackReturn on_cleanup(const LifecycleState&) override;
  InterfaceConfiguration command_interface_configuration() const override {
    return {individual,
            {params_.joint + "/position", params_.joint + "/kp",
             params_.joint + "/kd", params_.joint + "/effort"}};
  }
  InterfaceConfiguration state_interface_configuration() const override {
    return {individual, {params_.joint + "/position"}};
  }
  return_type update(const rclcpp::Time&, const rclcpp::Duration&) override;

 private:
  void replace(double position, double error, std::shared_ptr<RtGoal> goal);
  std::shared_ptr<ParamListener> listener_;
  Params params_;
  std::unique_ptr<InputBox> input_;
  rclcpp::Subscription<Reference>::SharedPtr subscription_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr monitor_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> publisher_;
  double lower_, upper_, goal_, target_, allowed_error_;
  double stationary_time_ = 0.0;
  double stall_anchor_ = 0.0;
};

CallbackReturn GripperController::on_init() {
  listener_ = std::make_shared<ParamListener>(get_node());
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_configure(const LifecycleState&) {
  params_ = listener_->get_params();
  auto model = urdf::parseURDF(get_robot_description());
  auto joint = model ? model->getJoint(params_.joint) : nullptr;
  if (!joint || !joint->limits) {
    RCLCPP_ERROR(get_node()->get_logger(), "Missing URDF limits for %s",
                 params_.joint.c_str());
    return CallbackReturn::ERROR;
  }
  lower_ = joint->limits->lower;
  upper_ = joint->limits->upper;
  input_ = std::make_unique<InputBox>();
  subscription_ = get_node()->create_subscription<Reference>(
      "~/reference", 1, [this](const Reference& msg) {
        if (!std::isfinite(msg.data)) {
          RCLCPP_WARN(get_node()->get_logger(),
                      "Discarding non-finite gripper reference");
          return;
        }
        replace(msg.data, params_.max_position_error, nullptr);
      });
  server_ = rclcpp_action::create_server<Action>(
      get_node(), "~/gripper_cmd",
      [this](const rclcpp_action::GoalUUID&,
             std::shared_ptr<const Action::Goal> goal) {
        const auto& cmd = goal->command;
        if (!input_->get().enabled || !std::isfinite(cmd.position) ||
            !std::isfinite(cmd.max_effort) || cmd.max_effort < 0.0)
          return rclcpp_action::GoalResponse::REJECT;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<Goal> goal) {
        auto response = rclcpp_action::CancelResponse::REJECT;
        input_->set([&](Input& in) {
          if (in.running && in.action->gh_ == goal) {
            in.action->preallocated_result_->position = in.measured_position;
            in.action->setCanceled(in.action->preallocated_result_);
            in.running = false;
            in.position.reset();
            in.allowed_error = params_.max_position_error;
            response = rclcpp_action::CancelResponse::ACCEPT;
          }
        });
        return response;
      },
      [this](std::shared_ptr<Goal> goal) {
        auto rt = std::make_shared<RtGoal>(goal);
        rt->execute();
        const auto& cmd = goal->get_goal()->command;
        replace(cmd.position,
                control::allowed_error(cmd.max_effort, params_.stiffness,
                                       params_.motor_per_joint_unit,
                                       params_.max_position_error),
                std::move(rt));
      });
  monitor_ =
      get_node()->create_wall_timer(std::chrono::milliseconds(10), [this] {
        if (auto action = input_->get().action) action->runNonRealtime();
      });
  publisher_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(
      get_node()->create_publisher<State>("~/controller_state",
                                          rclcpp::SystemDefaultsQoS()));
  std::lock_guard lock(publisher_->get_mutex());
  auto& msg = publisher_->msg_;
  msg.joint_names = {params_.joint};
  msg.interface_values.resize(1);
  auto& fields = msg.interface_values.front();
  fields.interface_names = {
      "goal", "target", "command",      "feedback/position",
      "kp",   "kd",     "allowed_error", "effort"};
  fields.values.resize(fields.interface_names.size());
  return CallbackReturn::SUCCESS;
}

void GripperController::replace(double position, double error,
                                std::shared_ptr<RtGoal> action) {
  std::shared_ptr<RtGoal> previous;
  input_->set([&](Input& in) {
    in.abort();
    previous = std::move(in.action);
    in.position = control::clamp_target(position, lower_, upper_);
    in.allowed_error = error;
    in.action = std::move(action);
    in.running = static_cast<bool>(in.action);
    in.new_goal = in.running;
    if (!in.enabled) in.abort();  // Deactivation can race goal acceptance.
  });
  // Deliver the old result before dropping the executor's last handle to it.
  if (previous) previous->runNonRealtime();
}

CallbackReturn GripperController::on_activate(const LifecycleState&) {
  const auto position = state_interfaces_[0].get_optional();
  if (!position) return CallbackReturn::ERROR;
  goal_ = target_ = stall_anchor_ = *position;
  allowed_error_ = params_.max_position_error;
  input_->set([this](Input& in) {
    in.abort();
    in.measured_position = goal_;
    in.position = goal_;
    in.allowed_error = allowed_error_;
    in.enabled = true;
  });
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_deactivate(const LifecycleState&) {
  input_->set([](Input& in) {
    in.enabled = false;
    in.abort();
  });
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_cleanup(const LifecycleState&) {
  subscription_.reset();
  monitor_.reset();
  if (auto action = input_->get().action) action->runNonRealtime();
  server_.reset();
  publisher_.reset();
  return CallbackReturn::SUCCESS;
}

return_type GripperController::update(const rclcpp::Time& time,
                                      const rclcpp::Duration& period) {
  const auto measured = state_interfaces_[0].get_optional();
  if (!measured) return return_type::ERROR;
  const double q = *measured;
  const double dt = period.seconds();
  if (std::abs(q - stall_anchor_) >
      params_.stall_velocity_threshold * params_.stall_timeout) {
    stall_anchor_ = q;
    stationary_time_ = 0.0;
  } else {
    stationary_time_ += dt;
  }
  double command, effort;
  auto write = [&] {
    target_ = control::rate_limit(target_, goal_, params_.max_velocity, dt);
    command = control::position_command(q, target_, allowed_error_);
    effort = control::friction_effort(target_, q, params_.friction_breakaway,
                                      params_.friction_error_scale,
                                      params_.motor_per_joint_unit);
    return command_interfaces_[0].set_value(command) &&
           command_interfaces_[1].set_value(params_.stiffness) &&
           command_interfaces_[2].set_value(params_.damping) &&
           command_interfaces_[3].set_value(effort);
  };
  bool written;
  auto tick = [&](Input& in) {
    in.measured_position = q;
    if (!in.position) in.position = target_ = q;
    goal_ = *in.position;
    allowed_error_ = in.allowed_error;
    written = write();
    if (!written || !in.running) return;
    if (in.new_goal) {
      stall_anchor_ = q;
      stationary_time_ = 0.0;
      in.new_goal = false;
    }
    const bool reached = std::abs(goal_ - q) < params_.goal_tolerance;
    const bool stalled = !reached && stationary_time_ >= params_.stall_timeout;
    if (reached || stalled) {
      auto& result = in.action->preallocated_result_;
      result->position = q;
      result->reached_goal = reached;
      result->stalled = stalled;
      in.action->setSucceeded(result);
      in.running = false;
    } else {
      in.action->trySetFeedback(
          [q](Action::Feedback& feedback) { feedback.position = q; });
    }
  };
  if (!input_->try_set(std::ref(tick))) written = write();
  if (!written) return return_type::ERROR;
  if (publisher_->trylock()) {
    publisher_->msg_.header.stamp = time;
    const std::array values{
        goal_,           target_,       command, q, params_.stiffness,
        params_.damping, allowed_error_, effort};
    std::copy(values.begin(), values.end(),
              publisher_->msg_.interface_values[0].values.begin());
    publisher_->unlockAndPublish();
  }
  return return_type::OK;
}
}  // namespace openarm_gripper_controller

PLUGINLIB_EXPORT_CLASS(openarm_gripper_controller::GripperController,
                       controller_interface::ControllerInterface)
