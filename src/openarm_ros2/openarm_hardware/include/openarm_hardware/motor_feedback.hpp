// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <openarm/canbus/can_socket.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <rclcpp/logger.hpp>

namespace openarm_hardware {

using Motor = openarm::damiao_motor::Motor;
using MITParam = openarm::damiao_motor::MITParam;
using Clock = std::chrono::steady_clock;
inline constexpr size_t ARM_DOF = 7;
inline constexpr double PARALLEL_MOTOR_RAD_PER_M = -1.0472 / 0.044;

inline std::optional<double> gripper_transmission(std::string_view ee_type, bool hand) {
  if (ee_type == "pinch_gripper") return 1.0;
  if (ee_type == "parallel_link" || (!hand && ee_type.empty())) return PARALLEL_MOTOR_RAD_PER_M;
  return std::nullopt;
}

enum class TimeoutAction { Warn, Stop };
inline std::optional<TimeoutAction> parse_timeout_action(std::string_view value) {
  if (value == "warn") return TimeoutAction::Warn;
  if (value == "stop") return TimeoutAction::Stop;
  return std::nullopt;
}

struct JointState {
  double position{}, velocity{}, effort{};
};

struct MotorAxis {
  MotorAxis(const Motor& device, std::string joint, double ratio, double kp, double kd);
  void hold(double position);

  const Motor& motor;
  std::string name;
  double motor_per_joint, kp, kd;
  JointState measured;
  MITParam command{};  // ROS joint coordinates, with motor-side gains.
  std::uint64_t valid_samples{}, malformed_frames{}, timeouts{};
  std::optional<Clock::time_point> last_sample;
  uint8_t status{};
  bool timed_out{};
  Clock::time_point next_enable{};
};

// One side of the robot. The caller owns the socket and the SDK motor objects.
class MotorBus {
 public:
  MotorBus(int fd, bool can_fd, openarm::canbus::BusStatus& bus_status,
           std::chrono::milliseconds timeout, TimeoutAction action);
  std::vector<MotorAxis> axes;
  bool activate();
  bool deactivate();
  bool read(Clock::time_point now);
  void write();
  void release(const std::vector<std::string>& interfaces);

 private:
  bool send(const MotorAxis& axis, const std::array<uint8_t, 8>& data);
  bool discard_pending(Clock::time_point deadline);
  bool receive(Clock::time_point now, bool monitor_status);
  bool accept_frame(MotorAxis& axis, const canfd_frame& frame, Clock::time_point now,
                    bool monitor_status);

  int fd_;
  bool can_fd_;
  openarm::canbus::BusStatus& bus_status_;
  std::chrono::milliseconds timeout_;
  TimeoutAction action_;
  rclcpp::Logger logger_;
  bool active_{};
  canfd_frame tx_frame_{};
  std::vector<uint8_t> decode_buffer_;
};

}  // namespace openarm_hardware
