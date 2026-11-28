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

#include <sys/socket.h>

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <openarm/damiao_motor/dm_motor_device.hpp>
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

  it = info.hardware_parameters.find("feedback_timeout_ms");
  if (it != info.hardware_parameters.end()) {
    int ms;
    const auto& text = it->second;
    const char* end = text.data() + text.size();
    const auto parsed = std::from_chars(text.data(), end, ms);
    if (parsed.ec != std::errc{} || parsed.ptr != end || ms <= 0) {
      RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"),
                   "feedback_timeout_ms must be a positive integer, got '%s'", text.c_str());
      return false;
    }
    feedback_timeout_ = std::chrono::milliseconds(ms);
  }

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

  // Initialize OpenArm with configurable CAN-FD setting
  RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"),
              "Initializing OpenArm on %s with CAN-FD %s...",
              can_interface_.c_str(), can_fd_ ? "enabled" : "disabled");
  openarm_ =
      std::make_unique<openarm::can::socket::OpenArm>(can_interface_, can_fd_);

  // Initialize arm motors with V10 defaults
  openarm_->init_arm_motors(DEFAULT_MOTOR_TYPES, DEFAULT_SEND_CAN_IDS,
                            DEFAULT_RECV_CAN_IDS);

  // Initialize gripper if enabled
  if (hand_) {
    RCLCPP_INFO(rclcpp::get_logger("OpenArmHW"), "Initializing gripper...");
    openarm_->init_gripper_motor(DEFAULT_GRIPPER_MOTOR_TYPE,
                                 DEFAULT_GRIPPER_SEND_CAN_ID,
                                 DEFAULT_GRIPPER_RECV_CAN_ID);
  }

  auto& collection = openarm_->get_master_can_device_collection();
  auto& socket = collection.get_can_socket();
  can_err_mask_t error_mask;
  socklen_t mask_size = sizeof(error_mask);
  const int fd = socket.get_socket_fd();
  if (getsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &error_mask, &mask_size) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "Cannot read CAN error filter: %s", strerror(errno));
    return CallbackReturn::ERROR;
  }
  error_mask |= CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
  if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &error_mask, sizeof(error_mask)) < 0) {
    RCLCPP_ERROR(rclcpp::get_logger("OpenArmHW"), "Cannot enable bus-off feedback: %s", strerror(errno));
    return CallbackReturn::ERROR;
  }
  bus_.emplace(fd, can_fd_, socket.get_bus_status(),
               feedback_timeout_, feedback_timeout_action_);
  auto& axes = bus_->axes;
  axes.reserve(ARM_DOF + hand_);
  const auto motor = [&](uint32_t recv_id) -> const Motor& {
    auto& device = *collection.get_devices().at(recv_id);
    return static_cast<openarm::damiao_motor::DMCANDevice&>(device).get_motor();
  };
  const auto prefix = "openarm_" + arm_prefix_;
  for (size_t i = 0; i < ARM_DOF; ++i) {
    axes.emplace_back(motor(DEFAULT_RECV_CAN_IDS[i]), prefix + "joint" + std::to_string(i + 1),
                      1.0, kp_[i], kd_[i]);
  }
  if (hand_) {
    axes.emplace_back(motor(DEFAULT_GRIPPER_RECV_CAN_ID), prefix + "finger_joint1",
                      gripper_motor_per_joint_, gripper_kp_, gripper_kd_);
  }
  bus_->start_worker();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_configure(const rclcpp_lifecycle::State&) {
  return bus_->read() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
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
  return bus_->activate() ? CallbackReturn::SUCCESS : CallbackReturn::FAILURE;
}

hardware_interface::CallbackReturn OpenArmHW::on_deactivate(const rclcpp_lifecycle::State&) {
  bus_->deactivate();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_error(const rclcpp_lifecycle::State&) {
  bus_->deactivate();
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn OpenArmHW::on_shutdown(const rclcpp_lifecycle::State&) {
  bus_->deactivate();
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type OpenArmHW::read(const rclcpp::Time&, const rclcpp::Duration&) {
  return bus_->read() ? hardware_interface::return_type::OK : hardware_interface::return_type::ERROR;
}

hardware_interface::return_type OpenArmHW::write(const rclcpp::Time&, const rclcpp::Duration&) {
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
