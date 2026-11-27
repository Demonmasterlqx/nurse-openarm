// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_device.hpp>

namespace openarm_hardware {

// Parallel-link position is in metres. The pinch gripper uses radians directly.
inline constexpr double PARALLEL_MOTOR_RAD_PER_M = -1.0472 / 0.044;

struct GripperJointState {
  double position, velocity, effort;
};

inline GripperJointState gripper_joint_state(const openarm::damiao_motor::Motor& motor,
                                            double motor_per_joint) {
  // Conjugate effort preserves power: joint effort * joint speed = motor torque * motor speed.
  return {motor.get_position() / motor_per_joint, motor.get_velocity() / motor_per_joint,
          motor.get_torque() * motor_per_joint};
}

// A motor answers an enable frame only in its next reply, so each motor gets
// at most one enable frame per interval.
inline constexpr std::chrono::milliseconds REENABLE_INTERVAL{100};

struct ReenableHistory {
  std::uint64_t responses = 0;
  std::uint64_t count = 0;
  std::chrono::steady_clock::time_point next_enable = std::chrono::steady_clock::time_point::min();
};

struct ReenableUpdate {
  ReenableHistory history;
  bool enable;
};

// Only a reply received since the last check counts: a motor that went silent
// keeps reporting the status of its last frame.
inline ReenableUpdate on_motor_status(ReenableHistory history, std::uint8_t status,
                                      std::uint64_t responses,
                                      std::chrono::steady_clock::time_point now) {
  const bool fresh = responses != history.responses;
  history.responses = responses;
  if (!fresh || status != static_cast<std::uint8_t>(openarm::damiao_motor::MotorError::DISABLED) ||
      now < history.next_enable) {
    return {history, false};
  }
  history.next_enable = now + REENABLE_INTERVAL;
  ++history.count;
  return {history, true};
}

// Homing replies can be stale while the other arm homes. Give the first
// cyclic command a full reply window, even when the link is already stale.
inline bool first_reply_window_elapsed(
    std::optional<std::chrono::steady_clock::time_point> first_write,
    std::chrono::steady_clock::time_point now, std::chrono::milliseconds timeout) {
  return first_write && now - *first_write > timeout;
}

enum class TimeoutAction { Warn, Stop };
enum class TimeoutResult { Continue, Warn, Error };

inline std::optional<TimeoutAction> parse_timeout_action(std::string_view value) {
  if (value == "warn") return TimeoutAction::Warn;
  if (value == "stop") return TimeoutAction::Stop;
  return std::nullopt;
}

struct TimeoutHistory {
  std::optional<std::uint64_t> responses_at_timeout;
  std::uint64_t count = 0;
  std::chrono::steady_clock::time_point next_warning = std::chrono::steady_clock::time_point::min();
};

struct TimeoutUpdate {
  TimeoutHistory history;
  TimeoutResult result;
};

inline TimeoutUpdate on_feedback_timeout(
    TimeoutAction action, TimeoutHistory history, std::uint64_t responses,
    std::chrono::steady_clock::time_point now) {
  if (action == TimeoutAction::Stop) return {history, TimeoutResult::Error};
  // A new reply separates two outages, even if the next read is already late.
  if (history.responses_at_timeout != responses) {
    history.responses_at_timeout = responses;
    ++history.count;
  }
  if (now < history.next_warning) return {history, TimeoutResult::Continue};
  history.next_warning = now + std::chrono::seconds(1);
  return {history, TimeoutResult::Warn};
}

}  // namespace openarm_hardware
