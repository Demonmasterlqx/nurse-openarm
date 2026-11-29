// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "openarm_hardware/openarm_simple_hardware.hpp"

#include <net/if.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/rclcpp.hpp"

namespace openarm_hardware {

OpenArmHW::OpenArmHW() = default;

bool OpenArmHW::parse_config(const hardware_interface::HardwareInfo& info) {
  // Parse CAN interface (default: can0)
  auto it = info.hardware_parameters.find("can_interface");
  can_interface_ = (it != info.hardware_parameters.end()) ? it->second : "can0";

  if (can_interface_.empty() || can_interface_.size() >= IFNAMSIZ) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "Invalid can_interface name '%s'", can_interface_.c_str());
    return false;
  }

  // Parse arm prefix (default: empty for single arm, "left_" or "right_" for
  // bimanual)
  it = info.hardware_parameters.find("arm_prefix");
  arm_prefix_ = (it != info.hardware_parameters.end()) ? it->second : "";

  // Parse gripper enable (default: true for V10)
  it = info.hardware_parameters.find("hand");
  if (it == info.hardware_parameters.end()) {
    hand_ = true;  // Default to true for V10
  } else {
    // Handle both "true"/"True" and "false"/"False"
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    hand_ = (value == "true");
  }

  // Parse CAN-FD enable (default: true for V10)
  it = info.hardware_parameters.find("can_fd");
  if (it == info.hardware_parameters.end()) {
    can_fd_ = true;  // Default to true for V10
  } else {
    // Handle both "true"/"True" and "false"/"False"
    std::string value = it->second;
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    can_fd_ = (value == "true");
  }

  auto positive_integer = [&](const char* name, int& value) {
    auto found = info.hardware_parameters.find(name);
    if (found == info.hardware_parameters.end()) return true;
    const auto& text = found->second;
    const char* end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, value);
    if (parsed.ec == std::errc{} && parsed.ptr == end && value > 0) return true;
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "%s must be a positive integer, got '%s'", name, text.c_str());
    return false;
  };
  int timeout_ms = feedback_timeout_.count();
  if (!positive_integer("feedback_timeout_ms", timeout_ms) ||
      !positive_integer("missing_motor_warning_cycles", missing_warning_cycles_)) return false;
  feedback_timeout_ = std::chrono::milliseconds(timeout_ms);

  it = info.hardware_parameters.find("feedback_timeout_action");
  if (it != info.hardware_parameters.end()) {
    const auto action = parse_timeout_action(it->second);
    if (!action) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "feedback_timeout_action must be 'warn' or 'stop', got '%s'", it->second.c_str());
      return false;
    }
    feedback_timeout_action_ = *action;
  }

  auto gain = [&](const std::string& name, double max, double& value) {
    auto found = info.hardware_parameters.find(name);
    if (found == info.hardware_parameters.end()) return true;
    const auto& text = found->second;
    const char* end = text.data() + text.size();
    auto parsed = std::from_chars(text.data(), end, value);
    if (parsed.ec == std::errc{} && parsed.ptr == end && std::isfinite(value) && value >= 0 && value <= max)
      return true;
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "%s must be finite in [0,%g], got '%s'",
                 name.c_str(), max, text.c_str());
    return false;
  };
  for (size_t i = 0; i < ARM_DOF; ++i) {
    if (!gain("kp" + std::to_string(i + 1), 500, kp_[i]) ||
        !gain("kd" + std::to_string(i + 1), 5, kd_[i])) return false;
  }
  // Parse ee_type (default: parallel_link for v10)
  it = info.hardware_parameters.find("ee_type");
  const auto ee_type = it != info.hardware_parameters.end() ? it->second : "parallel_link";
  const auto ratio = gripper_transmission(ee_type, hand_);
  if (!ratio) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "Unsupported ee_type '%s' (hand=%s)",
                 ee_type.c_str(), hand_ ? "true" : "false");
    return false;
  }
  gripper_motor_per_joint_ = *ratio;
  if (hand_ && (!gain("kp_hand", 500, gripper_kp_) || !gain("kd_hand", 5, gripper_kd_))) return false;

  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Configuration: CAN=%s, arm_prefix=%s, hand=%s, can_fd=%s",
              can_interface_.c_str(), arm_prefix_.c_str(),
              hand_ ? "enabled" : "disabled", can_fd_ ? "enabled" : "disabled");
  return true;
}

hardware_interface::CallbackReturn OpenArmHW::on_init(
    const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) !=
      CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  // Parse configuration
  if (!parse_config(info)) {
    return CallbackReturn::ERROR;
  }

  const auto side = arm_prefix_.substr(0, arm_prefix_.find_last_not_of('_') + 1);
  auto logger = rclcpp::get_logger("OpenArmHW");
  bus_.emplace(can_interface_, can_fd_, bus_status_, feedback_timeout_, feedback_timeout_action_,
               missing_warning_cycles_, side.empty() ? logger : logger.get_child(side));
  auto& axes = bus_->axes;
  axes.reserve(ARM_DOF + hand_);
  const auto prefix = "openarm_" + arm_prefix_;
  for (size_t i = 0; i < ARM_DOF; ++i) {
    axes.emplace_back(Motor(DEFAULT_MOTOR_TYPES[i], DEFAULT_SEND_CAN_IDS[i], DEFAULT_RECV_CAN_IDS[i]),
                      prefix + "joint" + std::to_string(i + 1), 1.0, kp_[i], kd_[i]);
  }
  if (hand_) {
    axes.emplace_back(Motor(DEFAULT_GRIPPER_MOTOR_TYPE, DEFAULT_GRIPPER_SEND_CAN_ID, DEFAULT_GRIPPER_RECV_CAN_ID),
                      prefix + "finger_joint1", gripper_motor_per_joint_, gripper_kp_, gripper_kd_);
  }
  const auto topic = side.empty() ? "/openarm/drive_state" : "/openarm/" + side + "/drive_state";
  auto node = get_node();
  drive_pub_ = node->create_publisher<DriveState>(topic, rclcpp::QoS(1).transient_local());
  enable_sub_ = node->create_subscription<Enable>("/openarm/enable", rclcpp::QoS(10).reliable().durability_volatile(),
      [this](Enable::ConstSharedPtr msg, const rclcpp::MessageInfo& info) {
        const auto& gid = info.get_rmw_message_info().publisher_gid.data;
        std::copy(std::begin(gid), std::end(gid), state_msg_.request_writer.begin());
        if (!msg->data) stop_pending_.store(true);
        request_.store(((request_.load() & ~1u) + 2u) | static_cast<unsigned>(msg->data));
      });
  state_timer_ = node->create_wall_timer(std::chrono::milliseconds(50), [this] { publish_drive_state(); });
  bus_->start_worker();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_configure(const rclcpp_lifecycle::State&) {
  return bus_->read(/*control_cycle=*/false) ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

std::vector<hardware_interface::StateInterface> OpenArmHW::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  for (auto& axis : bus_->axes) {
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_POSITION, &axis.measured.position);
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_VELOCITY, &axis.measured.velocity);
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_EFFORT, &axis.measured.effort);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> OpenArmHW::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (auto& axis : bus_->axes) {
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_POSITION, &axis.command.q);
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_VELOCITY, &axis.command.dq);
    interfaces.emplace_back(axis.name, hardware_interface::HW_IF_EFFORT, &axis.command.tau);
    interfaces.emplace_back(axis.name, HW_IF_KP, &axis.command.kp);
    interfaces.emplace_back(axis.name, HW_IF_KD, &axis.command.kd);
  }
  return interfaces;
}

hardware_interface::CallbackReturn OpenArmHW::on_activate(const rclcpp_lifecycle::State&) {
  processed_ = request_.load();  // Enabling requires a request after lifecycle activation.
  rejected_ = (processed_ & 1u) != 0;
  online_ = true;
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_deactivate(const rclcpp_lifecycle::State&) {
  stop_drives();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_error(const rclcpp_lifecycle::State&) {
  stop_drives();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_shutdown(const rclcpp_lifecycle::State&) {
  stop_drives();
  return CallbackReturn::SUCCESS;
}

void OpenArmHW::stop_drives() {
  online_ = false;
  bus_->deactivate();
  report_.store({processed_, bus_->feedback()});
}

void OpenArmHW::publish_drive_state() {
  const auto report = report_.load();
  if (report.request != request_.load()) return;  // The manager has not consumed this sample yet.
  state_msg_.requested_enable = (report.request & 1u) != 0;
  state_msg_.state = report.drives.state;
  state_msg_.unconfirmed_joints.clear();
  for (size_t i = 0; i < bus_->axes.size(); ++i) {
    if (report.drives.missing & (1u << i)) state_msg_.unconfirmed_joints.push_back(bus_->axes[i].name);
  }
  drive_pub_->publish(state_msg_);
}

hardware_interface::return_type OpenArmHW::read(const rclcpp::Time&, const rclcpp::Duration&) {
  const auto request = request_.load();
  if (stop_pending_.exchange(false)) bus_->request_disable();
  if (!bus_->read()) return hardware_interface::return_type::ERROR;
  if (request != processed_) {
    processed_ = request;
    rejected_ = (request & 1u) && (!online_ || !bus_->activate());
  }
  auto feedback = bus_->feedback();
  if (rejected_) feedback.state = DriveState::REJECTED;
  report_.store({processed_, feedback});
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type OpenArmHW::write(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!(request_.load() & 1u) || stop_pending_.load()) return hardware_interface::return_type::OK;
  return bus_->write() ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

hardware_interface::return_type OpenArmHW::perform_command_mode_switch(
    const std::vector<std::string>& start, const std::vector<std::string>& stop) {
  bus_->release(start, stop);
  return hardware_interface::return_type::OK;
}

}  // namespace openarm_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(openarm_hardware::OpenArmHW,
                       hardware_interface::SystemInterface)
