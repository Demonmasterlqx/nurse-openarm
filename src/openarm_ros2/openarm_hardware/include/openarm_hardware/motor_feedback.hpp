// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <boost/lockfree/queue.hpp>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <openarm_control_msgs/msg/drive_state.hpp>
#include <openarm/canbus/can_socket.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <rclcpp/logger.hpp>

namespace openarm_hardware {

using Motor = openarm::damiao_motor::Motor;
using MITParam = openarm::damiao_motor::MITParam;
using Clock = std::chrono::steady_clock;
inline constexpr size_t ARM_DOF = 7;
inline constexpr int DEFAULT_MISSING_WARNING_CYCLES = 100;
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

  Motor motor;
  std::string name, position_interface;
  double motor_per_joint, kp, kd;
  JointState measured;
  MITParam command{};  // ROS joint coordinates, with motor-side gains.
  std::uint64_t valid_samples{}, malformed_frames{}, timeouts{};
  std::optional<Clock::time_point> last_sample;
  uint8_t status{};
  uint32_t last_warning_cycle{};
  bool timed_out{};
  openarm::damiao_motor::CANPacket refresh;
  Clock::time_point next_enable{}, enable_deadline{};
  std::optional<Clock::time_point> tx_failure;
  std::chrono::system_clock::time_point enable_sent{}, disable_sent{};
  unsigned disable_attempts{}, disable_failures{};
  int disable_errno{};
  bool disabled_confirmed{}, tx_fault{};
};

// One side of the robot. A named CAN port can be reopened without moving the exported axes.
class MotorBus {
 public:
  MotorBus(std::string interface, bool can_fd, openarm::canbus::BusStatus& bus_status,
           std::chrono::milliseconds timeout, TimeoutAction action, int missing_warning_cycles, rclcpp::Logger logger);
  // Use an already-open socket with caller-owned lifetime.
  MotorBus(int fd, bool can_fd, openarm::canbus::BusStatus& bus_status,
           std::chrono::milliseconds timeout, TimeoutAction action,
           int missing_warning_cycles = DEFAULT_MISSING_WARNING_CYCLES);
  ~MotorBus();
  void start_worker();
  std::vector<MotorAxis> axes;
  // Called on the manager thread, separately from hardware lifecycle activation.
  bool activate();
  void request_disable();
  struct Feedback { uint8_t state, missing; };
  Feedback feedback() const;
  void deactivate();
  bool read(bool control_cycle = true);
  bool write();
  void release(const std::vector<std::string>& start, const std::vector<std::string>& stop);
  // After revocation the non-RT worker exclusively owns socket I/O until the deadline/ack.
  void service_disable();
  bool disabling() const { return disabling_.load(); }
  void log_diagnostics();

 private:
  enum class Event { Status, Timeout, Recovered, EnableTimeout, EnableSend, TxFailure, RxError, BusOff, Nonfinite, PortOffline, PortRecovered, PortOpenError };
  struct Diagnostic { Event event; size_t axis; int detail; };
  void report(Event event, size_t axis, int detail = 0);
  int send(uint32_t id, const uint8_t* data, size_t length);
  bool open_port();
  void port_lost();
  void record_port_error(int error);
  bool read_feedback();
  void report_missing_feedback(Clock::time_point now);
  void begin_disable();
  void send_disable(MotorAxis& axis);
  bool track_send(MotorAxis& axis, int error, Clock::time_point now);
  enum class Phase { Inactive, Activating, Active, Disabling };
  bool receive(Phase phase);
  bool accept_frame(MotorAxis& axis, const canfd_frame& frame,
                    std::chrono::system_clock::time_point stamp, Phase phase);

  std::string interface_;
  int fd_{-1};
  int port_error_{};  // Set by the socket owner, consumed by the manager after disable handover.
  uint32_t last_port_report_{};
  Clock::time_point next_open_{};
  bool can_fd_;
  openarm::canbus::BusStatus& bus_status_;
  std::chrono::milliseconds timeout_;
  TimeoutAction action_;
  rclcpp::Logger logger_;
  uint8_t claimed_positions_{};
  const uint32_t missing_warning_cycles_;
  uint32_t read_cycle_{};
  // The disable worker receives feedback while the manager counts missing-feedback cycles.
  std::array<std::atomic<Clock::rep>, ARM_DOF + 1> feedback_at_;
  bool active_{}, revoked_{}, lost_enable_{}, bus_off_{}, disable_fault_{};
  int rx_error_{};
  Clock::time_point next_refresh_{}, disable_deadline_{}, next_disable_{};
  std::atomic_bool disabling_{false}, exiting_{false};
  std::thread worker_;
  // Negative codes distinguish no failure, revocation pending and controller references in use.
  std::atomic_int activation_failure_{-1};
  boost::lockfree::queue<Diagnostic, boost::lockfree::capacity<128>> diagnostics_;
  std::atomic_uint64_t dropped_{}, unmatched_{};
  std::atomic_uint32_t last_unmatched_{};
  uint64_t logged_unmatched_{};
  std::vector<uint8_t> decode_buffer_;
};

}  // namespace openarm_hardware
