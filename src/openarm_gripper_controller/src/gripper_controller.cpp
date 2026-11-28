// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "gripper_control.hpp"
#include "openarm_gripper_controller/gripper_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/create_server.hpp"
#include "realtime_tools/realtime_publisher.hpp"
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
using State = control_msgs::msg::DynamicJointState;
using Reference = std_msgs::msg::Float64;
constexpr auto individual =
    controller_interface::interface_configuration_type::INDIVIDUAL;

enum class Status { Running, CancelRequested, Succeeded, Aborted, Canceled };

struct Completion {
  Status status = Status::Running;
  Action::Result result;
};

struct ActionState {
  std::shared_ptr<Goal> handle;
  std::shared_ptr<Completion> completion = std::make_shared<Completion>();
};

struct Input {
  double position{};
  // All cancellations received before this hold share one control-tick acknowledgement.
  std::shared_ptr<Completion> cancel_pending;
  double max_effort = 0.0;
  std::list<ActionState> actions;  // Acceptance order. Only executor callbacks add or remove.
  bool enabled = false;
  bool new_goal = false;
  double measured_position = 0.0;

  bool running() const { return !actions.empty() && actions.back().completion->status == Status::Running; }

  void finish(Status status) {
    actions.back().completion->status = status;
    actions.back().completion->result.position = measured_position;
  }
  void abort() {
    if (running()) finish(Status::Aborted);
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
  void replace(double position, double max_effort, std::shared_ptr<Goal> goal);
  void publish_actions();
  std::shared_ptr<ParamListener> listener_;
  Params params_;
  std::unique_ptr<InputBox> input_;
  rclcpp::Subscription<Reference>::SharedPtr subscription_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::TimerBase::SharedPtr monitor_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> publisher_;
  double lower_, upper_, velocity_limit_, nominal_period_, goal_, target_, submitted_, max_effort_;
  std::optional<double> cancel_hold_;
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
  velocity_limit_ = joint->limits->velocity;
  nominal_period_ = 1.0 / get_update_rate();
  input_ = std::make_unique<InputBox>();
  subscription_ = get_node()->create_subscription<Reference>(
      "~/reference", 1, [this](const Reference& msg) {
        if (!std::isfinite(msg.data)) {
          RCLCPP_WARN(get_node()->get_logger(),
                      "Discarding non-finite gripper reference");
          return;
        }
        replace(msg.data, 0.0, nullptr);
      });
  server_ = rclcpp_action::create_server<Action>(
      get_node(), "~/gripper_cmd",
      [this](const rclcpp_action::GoalUUID&,
             std::shared_ptr<const Action::Goal> goal) {
        const auto& cmd = goal->command;
        bool enabled;
        input_->get([&](const Input& in) { enabled = in.enabled; });
        if (!enabled || !std::isfinite(cmd.position) ||
            !std::isfinite(cmd.max_effort) || cmd.max_effort < 0.0)
          return rclcpp_action::GoalResponse::REJECT;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<Goal> goal) {
        auto response = rclcpp_action::CancelResponse::REJECT;
        input_->set([&](Input& in) {
          if (in.running() && in.actions.back().handle == goal) {
            auto& completion = in.actions.back().completion;
            if (in.cancel_pending) completion = in.cancel_pending;
            else in.cancel_pending = completion;
            completion->status = Status::CancelRequested;
            in.new_goal = false;
            response = rclcpp_action::CancelResponse::ACCEPT;
          }
        });
        return response;
      },
      [this](std::shared_ptr<Goal> goal) {
        const auto& cmd = goal->get_goal()->command;
        replace(cmd.position, cmd.max_effort, std::move(goal));
      });
  monitor_ = get_node()->create_wall_timer(std::chrono::milliseconds(10),
                                            [this] { publish_actions(); });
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

void GripperController::replace(double position, double max_effort, std::shared_ptr<Goal> action) {
  // Allocate the result and queue node before taking the lock shared with RT.
  std::list<ActionState> accepted;
  if (action) accepted.push_back({std::move(action)});
  input_->set([&](Input& in) {
    in.abort();
    in.position = control::clamp_target(position, lower_, upper_);
    in.max_effort = max_effort;
    in.new_goal = true;
    if (!accepted.empty()) {
      in.actions.splice(in.actions.end(), accepted);
      if (!in.enabled) in.abort();  // Deactivation can race goal acceptance.
    }
  });
}

void GripperController::publish_actions() {
  std::list<ActionState> finished;
  std::shared_ptr<Goal> active;
  double position;
  input_->set([&](Input& in) {
    auto end = std::find_if(in.actions.begin(), in.actions.end(), [](const auto& action) {
      const auto status = action.completion->status;
      return status == Status::Running || status == Status::CancelRequested;
    });
    finished.splice(finished.end(), in.actions, in.actions.begin(), end);
    if (in.running() && !in.new_goal) {
      active = in.actions.back().handle;
      position = in.measured_position;
    }
  });
  for (const auto& action : finished) {
    Action::Result::SharedPtr result(action.completion, &action.completion->result);
    if (action.completion->status == Status::Succeeded) action.handle->succeed(result);
    else if (action.completion->status == Status::Canceled) action.handle->canceled(result);
    else action.handle->abort(result);
  }
  if (active) {
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->position = position;
    active->publish_feedback(feedback);
  }
}

CallbackReturn GripperController::on_activate(const LifecycleState&) {
  const auto position = state_interfaces_[0].get_optional();
  if (!position) return CallbackReturn::ERROR;
  goal_ = target_ = stall_anchor_ = *position;
  const auto previous = command_interfaces_[0].get_optional();
  submitted_ = previous && std::isfinite(*previous) ? *previous : *position;
  cancel_hold_.reset();
  max_effort_ = 0.0;
  input_->set([this](Input& in) {
    in.abort();
    in.measured_position = goal_;
    in.position = goal_;
    in.max_effort = max_effort_;
    in.new_goal = false;
    in.enabled = true;
  });
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_deactivate(const LifecycleState&) {
  input_->set([](Input& in) {
    in.enabled = false;
    in.abort();
    if (in.cancel_pending) {
      in.cancel_pending->status = Status::Aborted;
      in.cancel_pending->result.position = in.measured_position;
      in.cancel_pending.reset();
    }
  });
  return CallbackReturn::SUCCESS;
}

CallbackReturn GripperController::on_cleanup(const LifecycleState&) {
  subscription_.reset();
  monitor_.reset();
  publish_actions();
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
  double command, effort, allowed_error, kp;
  auto write = [&] {
    target_ = control::rate_limit(target_, goal_, params_.max_velocity, dt);
    allowed_error = control::allowed_error(max_effort_, params_.stiffness,
                                           params_.motor_per_joint_unit, params_.max_position_error);
    const double desired = control::position_command(q, target_, allowed_error);
    const double step_period = std::min(dt, nominal_period_);
    command = std::clamp(control::rate_limit(submitted_, desired, velocity_limit_, step_period),
                         lower_, upper_);
    if (!command_interfaces_[0].set_value(command)) return false;
    const auto actual = command_interfaces_[0].get_optional();
    if (!actual) return false;
    submitted_ = command = *actual;
    const double motor_error = std::abs(command - q) * params_.motor_per_joint_unit;
    kp = params_.stiffness;
    if (max_effort_ > 0.0 && kp * motor_error > max_effort_) kp = max_effort_ / motor_error;
    effort = control::friction_effort(target_, q, params_.friction_breakaway,
                                      params_.friction_error_scale,
                                      params_.motor_per_joint_unit);
    if (cancel_hold_) effort = 0.0;
    effort = control::limit_friction_effort(effort, command - q, max_effort_,
                                            kp, params_.motor_per_joint_unit);
    return command_interfaces_[1].set_value(kp) &&
           command_interfaces_[2].set_value(params_.damping) &&
           command_interfaces_[3].set_value(effort);
  };
  bool written;
  auto tick = [&](Input& in) {
    in.measured_position = q;
    if (in.cancel_pending) {
      if (!cancel_hold_) cancel_hold_ = std::clamp(q, lower_, upper_);
      goal_ = target_ = *cancel_hold_;
      written = write();
      if (written && command == goal_) {
        in.cancel_pending->status = Status::Canceled;
        in.cancel_pending->result.position = q;
        if (!in.new_goal) in.position = goal_;
        in.cancel_pending.reset();
        cancel_hold_.reset();
      }
      return;
    }
    goal_ = in.position;
    max_effort_ = in.max_effort;
    if (in.new_goal) {
      if ((target_ > q && goal_ < target_) || (target_ < q && goal_ > target_)) target_ = q;
      stall_anchor_ = q;
      stationary_time_ = 0.0;
      in.new_goal = false;
    }
    written = write();
    if (!written || !in.running()) return;
    const bool reached = std::abs(goal_ - q) < params_.goal_tolerance &&
                         std::abs(goal_ - command) < params_.goal_tolerance;
    const bool stalled = !reached && stationary_time_ >= params_.stall_timeout;
    if (reached || stalled) {
      in.actions.back().completion->result.reached_goal = reached;
      in.actions.back().completion->result.stalled = stalled;
      in.finish(Status::Succeeded);
    }
  };
  if (!input_->try_set(std::ref(tick))) written = write();
  if (!written) return return_type::ERROR;
  if (publisher_->trylock()) {
    publisher_->msg_.header.stamp = time;
    const std::array values{
        goal_,           target_,       command, q, kp,
        params_.damping, allowed_error, effort};
    std::copy(values.begin(), values.end(),
              publisher_->msg_.interface_values[0].values.begin());
    publisher_->unlockAndPublish();
  }
  return return_type::OK;
}
}  // namespace openarm_gripper_controller

PLUGINLIB_EXPORT_CLASS(openarm_gripper_controller::GripperController,
                       controller_interface::ControllerInterface)
