// SPDX-License-Identifier: Apache-2.0

#include "openarm_hardware/motor_feedback.hpp"

#include <linux/can/error.h>
#include <sys/socket.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <system_error>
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
    : motor(device), name(std::move(joint)), motor_per_joint(ratio), kp(p), kd(d),
      refresh(openarm::damiao_motor::CanPacketEncoder::create_refresh_command(motor)) {
  hold(0.0);
}

void MotorAxis::hold(double position) { command = {kp, kd, position, 0.0, 0.0}; }

MotorBus::MotorBus(int fd, bool can_fd, openarm::canbus::BusStatus& bus_status,
                   std::chrono::milliseconds timeout, TimeoutAction action)
    : fd_(fd), can_fd_(can_fd), bus_status_(bus_status), timeout_(timeout), action_(action),
      logger_(rclcpp::get_logger("OpenArmHW")), decode_buffer_(8) {
  const int enabled = 1;
  if (setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0)
    throw std::system_error(errno, std::generic_category(), "SO_TIMESTAMPNS");
}

MotorBus::~MotorBus() {
  exiting_ = true;
  if (worker_.joinable()) worker_.join();
}

void MotorBus::start_worker() {
  worker_ = std::thread([this] {
    while (!exiting_.load() || disabling()) {
      service_disable();
      log_diagnostics();
      std::this_thread::sleep_for(5ms);
    }
  });
}

int MotorBus::send(uint32_t id, const uint8_t* data, size_t length) {
  canfd_frame frame{};
  frame.can_id = id;
  frame.len = length;
  frame.flags = can_fd_ ? CANFD_BRS : 0;
  std::copy_n(data, length, frame.data);
  const size_t size = can_fd_ ? CANFD_MTU : CAN_MTU;
  if (::send(fd_, &frame, size, MSG_DONTWAIT) == static_cast<ssize_t>(size)) {
    ++bus_status_.writes_ok;
    return 0;
  }
  const int error = errno;
  bus_status_.record_write_failure(error);
  return error;
}

void MotorBus::report(Event event, size_t axis, int detail) {
  if (!diagnostics_.push({event, axis, detail})) ++dropped_;
}

void MotorBus::log_diagnostics() {
  static constexpr const char* descriptions[]{"motor status", "feedback timeout", "feedback recovered",
      "ENABLED confirmation timeout", "enable send errno", "persistent send error", "receive errno", "CAN bus-off", "nonfinite MIT command"};
  const int missing = activation_failure_.exchange(-1);
  if (missing == -2) {
    RCLCPP_ERROR(logger_, "Activation refused until the disable transition is resolved (unmatched %lu, last ID 0x%X)",
                 unmatched_.load(), last_unmatched_.load());
  } else if (missing >= 0) {
    std::string names;
    for (size_t i = 0; i < axes.size(); ++i) {
      if (missing & (1 << i)) {
        if (!names.empty()) names += ", ";
        names += axes[i].name;
      }
    }
    RCLCPP_ERROR(logger_, "Activation refused, missing fresh/ready feedback: [%s], unmatched %lu, last ID 0x%X",
                 names.c_str(), unmatched_.load(), last_unmatched_.load());
  }
  Diagnostic d;
  for (int i = 0; i < 8 && diagnostics_.pop(d); ++i) {
    RCLCPP_WARN(logger_, "%s: %s (%d)", axes[d.axis].name.c_str(), descriptions[static_cast<int>(d.event)], d.detail);
  }
  if (auto dropped = dropped_.exchange(0)) RCLCPP_WARN(logger_, "Dropped %lu diagnostics", dropped);
  const auto count = unmatched_.load();
  if (count != logged_unmatched_) {
    logged_unmatched_ = count;
    RCLCPP_WARN(logger_, "Unmatched frames: %lu, last CAN ID 0x%X", count, last_unmatched_.load());
  }
}

bool MotorBus::activate() {
  if (disabling() || disable_fault_) {
    activation_failure_.store(-2);
    return false;
  }
  const bool received = receive(Phase::Activating);
  const auto now = Clock::now();
  int missing = 0;
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto& axis = axes[i];
    if (!axis.last_sample || now - *axis.last_sample > timeout_ ||
        (revoked_ && !axis.disabled_confirmed) || axis.status > 1) {
      missing |= 1 << i;
    }
  }
  if (!received || missing || (bus_off_ && action_ == TimeoutAction::Stop)) {
    activation_failure_.store(missing);
    begin_disable();
    return false;
  }
  revoked_ = false;
  for (auto& axis : axes) {
    axis.hold(axis.measured.position);
    const int error = send(axis.motor.get_send_can_id(), enable.data(), enable.size());
    if (error) {
      report(Event::EnableSend, &axis - axes.data(), error);
      activation_failure_.store(1 << (&axis - axes.data()));
      deactivate();
      return false;
    }
    axis.enable_sent = std::chrono::system_clock::now();
    axis.enable_deadline = now + activation_timeout;
    axis.next_enable = now + reenable_interval;
    axis.tx_failure.reset();
    axis.tx_fault = false;
    axis.timed_out = false;
  }
  active_ = true;
  return true;
}

void MotorBus::send_disable(MotorAxis& axis) {
  axis.disable_errno = send(axis.motor.get_send_can_id(), disable.data(), disable.size());
  ++axis.disable_attempts;
  if (axis.disable_errno) ++axis.disable_failures;
  if (!axis.disable_errno && axis.disable_sent == std::chrono::system_clock::time_point{})
    axis.disable_sent = std::chrono::system_clock::now();
}

void MotorBus::deactivate() {
  if (!revoked_) begin_disable();
}

void MotorBus::begin_disable() {
  active_ = false;
  revoked_ = true;
  const auto now = Clock::now();
  disable_deadline_ = now + activation_timeout;
  next_disable_ = now + 10ms;
  for (auto& axis : axes) {
    axis.disabled_confirmed = false;
    axis.disable_sent = {};
    axis.disable_attempts = axis.disable_failures = 0;
    axis.last_sample.reset();
    send_disable(axis);
  }
  disabling_.store(true);
}

void MotorBus::service_disable() {
  if (!disabling()) return;
  if (!receive(Phase::Disabling)) disable_fault_ = true;
  const auto now = Clock::now();
  bool complete = true;
  for (auto& axis : axes) {
    if (!axis.disabled_confirmed) {
      complete = false;
      if (now >= next_disable_ && now < disable_deadline_) send_disable(axis);
    }
  }
  if (now >= next_disable_) next_disable_ = now + 10ms;
  if (!complete && now < disable_deadline_) return;
  if (!complete && action_ == TimeoutAction::Stop) disable_fault_ = true;
  for (const auto& axis : axes) {
    if (axis.disabled_confirmed) {
      RCLCPP_INFO(logger_, "%s DISABLED confirmed, sends=%u failures=%u last_errno=%d", axis.name.c_str(),
                  axis.disable_attempts, axis.disable_failures, axis.disable_errno);
    } else {
      RCLCPP_ERROR(logger_, "%s DISABLED unconfirmed, sends=%u failures=%u last_errno=%d", axis.name.c_str(),
                   axis.disable_attempts, axis.disable_failures, axis.disable_errno);
    }
  }
  disabling_.store(false);
}

bool MotorBus::accept_frame(MotorAxis& axis, const canfd_frame& frame,
                            std::chrono::system_clock::time_point stamp, Phase phase) {
  if (frame.can_id != axis.motor.get_recv_can_id() || frame.len > 8) {
    ++axis.malformed_frames;
    return true;
  }
  decode_buffer_.resize(frame.len);
  std::copy_n(frame.data, frame.len, decode_buffer_.begin());
  const auto state = openarm::damiao_motor::CanPacketDecoder::parse_motor_state_data(axis.motor, decode_buffer_);
  if (!state.valid || (frame.data[0] & 0x0f) != axis.motor.get_send_can_id()) {
    ++axis.malformed_frames;
    return true;
  }
  const auto now = Clock::now();
  const auto age = std::chrono::system_clock::now() - stamp;
  if (age < 0ns || age > timeout_) return true;
  if (revoked_ && axis.disable_sent != std::chrono::system_clock::time_point{} && stamp >= axis.disable_sent)
    axis.disabled_confirmed = state.error_code == 0;
  if (phase == Phase::Disabling) return true;  // State interfaces remain owned by controller_manager.
  const size_t i = &axis - axes.data();
  if (active_ && axis.status != state.error_code) report(Event::Status, i, state.error_code);
  axis.status = state.error_code;
  ++axis.valid_samples;
  axis.last_sample = now - age;
  const double ratio = axis.motor_per_joint;
  axis.measured = {state.position / ratio, state.velocity / ratio, state.torque * ratio};
  if (phase == Phase::Activating && axis.status > 1) {
    report(Event::Status, i, axis.status);
    return false;
  }
  if (phase != Phase::Active) return true;
  if (axis.timed_out) report(Event::Recovered, i);
  axis.timed_out = false;
  if (axis.status > 1 && action_ == TimeoutAction::Stop) return false;
  if (axis.status == 1 && stamp >= axis.enable_sent && *axis.last_sample <= axis.enable_deadline)
    axis.enable_deadline = {};
  if (axis.status == 0) {
    if (axis.enable_deadline == Clock::time_point{}) axis.enable_deadline = now + activation_timeout;
    if (now >= axis.next_enable && (now < axis.enable_deadline || action_ == TimeoutAction::Warn)) {
      send(axis.motor.get_send_can_id(), enable.data(), enable.size());
      axis.next_enable = now + reenable_interval;
    }
  }
  return true;
}

bool MotorBus::receive(Phase phase) {
  for (int i = 0; i < 64; ++i) {
    canfd_frame frame{};
    iovec io{&frame, sizeof(frame)};
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))];
    msghdr msg{};
    msg.msg_iov = &io;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    const auto bytes = recvmsg(fd_, &msg, MSG_DONTWAIT);
    if (bytes < 0) {
      const int error = errno;
      if (error == EINTR) continue;
      if (error == EAGAIN || error == EWOULDBLOCK) { rx_error_ = 0; break; }
      if (rx_error_ != error) report(Event::RxError, 0, error);
      rx_error_ = error;
      return action_ != TimeoutAction::Stop;
    }
    if (frame.can_id & CAN_ERR_FLAG) {
      bus_status_.record_error_frame(frame.can_id, frame.data, frame.len);
      if (frame.can_id & CAN_ERR_RESTARTED) bus_off_ = false;
      if (frame.can_id & CAN_ERR_BUSOFF) {
        if (!bus_off_) report(Event::BusOff, 0);
        bus_off_ = true;
        if (action_ == TimeoutAction::Stop) return false;
      }
      continue;
    }
    const auto id = frame.can_id & CAN_EFF_MASK;
    auto axis = std::find_if(axes.begin(), axes.end(), [&](const auto& a) { return a.motor.get_recv_can_id() == id; });
    if (axis == axes.end()) {
      last_unmatched_ = id;
      ++unmatched_;
      continue;
    }
    const auto* c = CMSG_FIRSTHDR(&msg);
    if ((bytes != CAN_MTU && !(can_fd_ && bytes == CANFD_MTU)) || !c ||
        c->cmsg_level != SOL_SOCKET || c->cmsg_type != SCM_TIMESTAMPNS) {
      ++axis->malformed_frames;
      continue;
    }
    timespec ts;
    std::memcpy(&ts, CMSG_DATA(c), sizeof(ts));
    const std::chrono::system_clock::time_point stamp{std::chrono::seconds(ts.tv_sec) + std::chrono::nanoseconds(ts.tv_nsec)};
    if (!accept_frame(*axis, frame, stamp, phase)) return false;
  }
  return true;
}

bool MotorBus::track_send(MotorAxis& axis, int error, Clock::time_point now) {
  if (error == 0) {
    axis.tx_failure.reset();
    axis.tx_fault = false;
  } else if (!axis.tx_failure) {
    axis.tx_failure = now;
  } else if (now - *axis.tx_failure >= timeout_) {
    if (!axis.tx_fault) report(Event::TxFailure, &axis - axes.data(), error);
    axis.tx_fault = true;
    if (action_ == TimeoutAction::Stop) {
      deactivate();
      return false;
    }
  }
  return true;
}

bool MotorBus::read() {
  if (disabling()) return true;
  if (std::exchange(disable_fault_, false)) return false;
  if (!receive(active_ ? Phase::Active : Phase::Inactive)) {
    deactivate();
    return false;
  }
  const auto now = Clock::now();
  if (!active_) {
    if (now >= next_refresh_) {
      for (auto& axis : axes) {
        const auto& query = axis.refresh;
        if (!track_send(axis, send(query.send_can_id, query.data.data(), query.data.size()), now)) return false;
      }
      next_refresh_ = now + std::min(timeout_ / 2, 10ms);
    }
    return true;
  }
  for (size_t i = 0; i < axes.size(); ++i) {
    auto& axis = axes[i];
    if (now - *axis.last_sample > timeout_ && !axis.timed_out) {
      ++axis.timeouts;
      axis.timed_out = true;
      report(Event::Timeout, i);
      if (action_ == TimeoutAction::Stop) { deactivate(); return false; }
    }
    if (axis.enable_deadline != Clock::time_point{} && now >= axis.enable_deadline) {
      report(Event::EnableTimeout, i);
      axis.enable_deadline = Clock::time_point::max();
      if (action_ == TimeoutAction::Stop) { deactivate(); return false; }
    }
  }
  return true;
}

bool MotorBus::write() {
  if (!active_) return true;
  const auto now = Clock::now();
  for (size_t i = 0; i < axes.size(); ++i) {
    auto& axis = axes[i];
    auto cmd = axis.command;
    cmd.q *= axis.motor_per_joint;
    cmd.tau /= axis.motor_per_joint;
    if (!std::isfinite(cmd.q) || !std::isfinite(cmd.dq) || !std::isfinite(cmd.tau) ||
        !std::isfinite(cmd.kp) || !std::isfinite(cmd.kd)) {
      report(Event::Nonfinite, i);
      deactivate();
      return false;
    }
    if (i == ARM_DOF) cmd.dq = 0.0;
    const auto payload = mit_payload(axis.motor, cmd);
    if (!track_send(axis, send(axis.motor.get_send_can_id(), payload.data(), payload.size()), now))
      return false;
  }
  return true;
}

void MotorBus::release(const std::vector<std::string>& start, const std::vector<std::string>& stop) {
  for (const auto& key : stop) {
    if (std::find(start.begin(), start.end(), key) != start.end()) continue;
    const auto split = key.find('/');
    const std::string_view path(key);
    for (auto& axis : axes) {
      if (axis.name != path.substr(0, split)) continue;
      const auto field = path.substr(split + 1);
      if (field == "position") axis.command.q = axis.measured.position;
      else if (field == "velocity") axis.command.dq = 0;
      else if (field == "effort") axis.command.tau = 0;
      else if (field == "kp") axis.command.kp = axis.kp;
      else if (field == "kd") axis.command.kd = axis.kd;
    }
  }
}

}  // namespace openarm_hardware
