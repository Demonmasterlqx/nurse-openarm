// SPDX-License-Identifier: Apache-2.0

#include "openarm_hardware/motor_feedback.hpp"

#include <poll.h>
#include <sys/socket.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <utility>

#include <rclcpp/logging.hpp>

namespace openarm_hardware {
namespace {
using namespace std::chrono_literals;
using Payload = std::array<uint8_t, 8>;
constexpr Payload enable{255, 255, 255, 255, 255, 255, 255, 0xfc};
constexpr Payload disable{255, 255, 255, 255, 255, 255, 255, 0xfd};
constexpr auto activation_timeout = 300ms;
constexpr auto reenable_interval = 100ms;

// The SDK's MIT encoder returns an owning vector. Keep its wire format and
// quantization, using the SDK's per-motor limits and a fixed payload.
uint16_t quantize(double value, double low, double high, unsigned max_code) {
  const double bounded = std::max(low, std::min(value, high));
  return static_cast<uint16_t>((bounded - low) / (high - low) * max_code);
}

Payload mit_payload(const Motor& motor, const MITParam& cmd) {
  const auto limits = Motor::get_limit_param(motor.get_motor_type());
  const auto q = quantize(cmd.q, -limits.pMax, limits.pMax, 65535);
  const auto v = quantize(cmd.dq, -limits.vMax, limits.vMax, 4095);
  const auto p = quantize(cmd.kp, 0, 500, 4095);
  const auto d = quantize(cmd.kd, 0, 5, 4095);
  const auto t = quantize(cmd.tau, -limits.tMax, limits.tMax, 4095);
  return {uint8_t(q >> 8), uint8_t(q), uint8_t(v >> 4), uint8_t((v << 4) | (p >> 8)),
          uint8_t(p), uint8_t(d >> 4), uint8_t((d << 4) | (t >> 8)), uint8_t(t)};
}
}  // namespace

MotorAxis::MotorAxis(const Motor& device, std::string joint, double ratio, double p, double d)
    : motor(device), name(std::move(joint)), motor_per_joint(ratio), kp(p), kd(d) {
  hold(0.0);
}

void MotorAxis::hold(double position) { command = {kp, kd, position, 0.0, 0.0}; }

MotorBus::MotorBus(int fd, bool can_fd, openarm::canbus::BusStatus& bus_status,
                   std::chrono::milliseconds timeout, TimeoutAction action)
    : fd_(fd), can_fd_(can_fd), bus_status_(bus_status), timeout_(timeout), action_(action),
      logger_(rclcpp::get_logger("OpenArmHW")), decode_buffer_(8) {
  tx_frame_.len = 8;
  tx_frame_.flags = can_fd_ ? CANFD_BRS : 0;
}

bool MotorBus::send(const MotorAxis& axis, const Payload& data) {
  // Linux defines identical CAN / CAN FD offsets for id, length and payload.
  tx_frame_.can_id = axis.motor.get_send_can_id();
  std::copy(data.begin(), data.end(), tx_frame_.data);
  const size_t size = can_fd_ ? CANFD_MTU : CAN_MTU;
  if (::send(fd_, &tx_frame_, size, MSG_DONTWAIT) == static_cast<ssize_t>(size)) {
    ++bus_status_.writes_ok;
    return true;
  }
  bus_status_.record_write_failure(errno);
  return false;
}

bool MotorBus::discard_pending(Clock::time_point deadline) {
  canfd_frame frame{};
  while (Clock::now() < deadline) {
    if (::recv(fd_, &frame, sizeof(frame), MSG_DONTWAIT) < 0) {
      if (errno == EINTR) continue;
      return errno == EAGAIN || errno == EWOULDBLOCK;
    }
    if (frame.can_id & CAN_ERR_FLAG) {
      bus_status_.record_error_frame(frame.can_id, frame.data, frame.len);
    }
  }
  return false;
}

bool MotorBus::activate() {
  const auto deadline = Clock::now() + activation_timeout;
  for (auto& axis : axes) {
    axis.last_sample.reset();
    axis.timed_out = false;
  }
  if (discard_pending(deadline)) {
    const auto enabled_at = Clock::now();
    for (auto& axis : axes) {
      send(axis, enable);
      axis.next_enable = enabled_at + reenable_interval;
    }
    pollfd socket{fd_, POLLIN, 0};
    for (auto now = Clock::now(); now < deadline; now = Clock::now()) {
      const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
      const int ready = ::poll(&socket, 1, static_cast<int>(remaining.count()));
      if (ready < 0 && errno == EINTR) continue;
      now = Clock::now();
      if (ready <= 0 || !(socket.revents & POLLIN) || now >= deadline) break;
      if (!receive(now, true)) return false;
      if (std::all_of(axes.begin(), axes.end(), [](const MotorAxis& axis) {
            return axis.last_sample.has_value();
          })) {
        for (auto& axis : axes) axis.hold(axis.measured.position);
        active_ = true;
        return true;
      }
    }
  }
  deactivate();
  std::string missing;
  for (const auto& axis : axes) {
    if (!axis.last_sample) {
      if (!missing.empty()) missing += ", ";
      missing += axis.name;
    }
  }
  RCLCPP_ERROR(logger_, "Activation failed, missing feedback from %s", missing.c_str());
  return false;
}

bool MotorBus::deactivate() {
  active_ = false;
  size_t rejected = 0;
  for (const auto& axis : axes) {
    if (!send(axis, disable)) ++rejected;
  }
  if (rejected) {
    RCLCPP_ERROR(logger_, "Socket rejected %zu disable frames (last errno %d)",
                 rejected, bus_status_.last_write_errno);
  }
  return rejected == 0;
}

bool MotorBus::accept_frame(MotorAxis& axis, const canfd_frame& frame, Clock::time_point now,
                            bool monitor_status) {
  if (frame.can_id != axis.motor.get_recv_can_id() || frame.len > 8) {
    ++axis.malformed_frames;
    return true;
  }
  decode_buffer_.resize(frame.len);  // Capacity for all eight bytes was allocated at init.
  std::copy_n(frame.data, frame.len, decode_buffer_.begin());
  const auto state = openarm::damiao_motor::CanPacketDecoder::parse_motor_state_data(
      axis.motor, decode_buffer_);
  if (!state.valid || (frame.data[0] & 0x0f) != axis.motor.get_send_can_id()) {
    ++axis.malformed_frames;
    return true;
  }
  const bool changed = axis.last_sample ? axis.status != state.error_code : state.error_code != 1;
  axis.status = state.error_code;
  ++axis.valid_samples;
  axis.last_sample = now;
  const double ratio = axis.motor_per_joint;
  axis.measured = {state.position / ratio, state.velocity / ratio, state.torque * ratio};
  if (!monitor_status) return true;
  if (axis.timed_out) {
    RCLCPP_INFO(logger_, "%s feedback recovered", axis.name.c_str());
    axis.timed_out = false;
  }
  if (axis.status > 1 && action_ == TimeoutAction::Stop) {
    deactivate();
    RCLCPP_ERROR(logger_, "%s motor fault 0x%X", axis.name.c_str(), unsigned(axis.status));
    return false;
  }
  if (changed) {
    if (axis.status == 1) {
      RCLCPP_INFO(logger_, "%s enabled", axis.name.c_str());
    } else {
      RCLCPP_WARN(logger_, "%s motor status 0x%X", axis.name.c_str(), unsigned(axis.status));
    }
  }
  if (active_ && axis.status == 0 && now >= axis.next_enable) {
    send(axis, enable);
    axis.next_enable = now + reenable_interval;
  }
  return true;
}

bool MotorBus::receive(Clock::time_point now, bool monitor_status) {
  // Match the SDK's receive budget. An error-frame flood must leave time for the other arm.
  for (int i = 0; i < 64; ++i) {
    canfd_frame frame{};
    const auto bytes = ::recv(fd_, &frame, sizeof(frame), MSG_DONTWAIT);
    if (bytes < 0) break;
    if (frame.can_id & CAN_ERR_FLAG) {
      bus_status_.record_error_frame(frame.can_id, frame.data, frame.len);
      continue;
    }
    const auto id = frame.can_id & CAN_EFF_MASK;
    for (auto& axis : axes) {
      if (axis.motor.get_recv_can_id() != id) continue;
      if (bytes != CAN_MTU && !(can_fd_ && bytes == CANFD_MTU)) {
        ++axis.malformed_frames;
      } else if (!accept_frame(axis, frame, now, monitor_status)) {
        return false;
      }
      break;
    }
  }
  return true;
}

bool MotorBus::read(Clock::time_point now) {
  if (!receive(now, active_)) return false;
  if (!active_) return true;
  for (auto& axis : axes) {
    const auto elapsed = now - *axis.last_sample;
    if (elapsed <= timeout_ || axis.timed_out) continue;
    ++axis.timeouts;
    const double ms = std::chrono::duration<double, std::milli>(elapsed).count();
    if (action_ == TimeoutAction::Stop) {
      deactivate();
      RCLCPP_ERROR(logger_, "%s feedback timeout (%.1f ms)", axis.name.c_str(), ms);
      return false;
    }
    axis.timed_out = true;
    RCLCPP_WARN(logger_, "%s feedback timeout (%.1f ms, outage %" PRIu64 ")",
                axis.name.c_str(), ms, axis.timeouts);
  }
  return true;
}

void MotorBus::write() {
  if (!active_) return;
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto& axis = axes[i];
    auto cmd = axis.command;
    cmd.q *= axis.motor_per_joint;
    if (i == ARM_DOF) cmd.dq = 0.0;
    cmd.tau /= axis.motor_per_joint;
    send(axis, mit_payload(axis.motor, cmd));
  }
}

void MotorBus::release(const std::vector<std::string>& interfaces) {
  for (const auto& key : interfaces) {
    const auto name = std::string_view(key).substr(0, key.find('/'));
    for (auto& axis : axes) {
      if (axis.name == name) axis.hold(axis.measured.position);
    }
  }
}

}  // namespace openarm_hardware
