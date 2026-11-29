// SPDX-License-Identifier: Apache-2.0

#include "openarm_hardware/motor_feedback.hpp"

#include <linux/can/error.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <limits>
#include <system_error>
#include <utility>

#include <rclcpp/logging.hpp>

namespace openarm_hardware {
namespace {
using namespace std::chrono_literals;
using DriveState = openarm_control_msgs::msg::DriveState;
using Payload = std::array<uint8_t, 8>;
constexpr Payload enable{255, 255, 255, 255, 255, 255, 255, 0xfc};
constexpr Payload disable{255, 255, 255, 255, 255, 255, 255, 0xfd};
constexpr auto activation_timeout = 300ms;
constexpr auto reenable_interval = 100ms;

bool port_unavailable(int error) {
  return error == ENODEV || error == ENXIO || error == ENETDOWN;
}

int bind_port(int fd, const std::string& name, bool can_fd) {
  ifreq link{};
  std::strncpy(link.ifr_name, name.c_str(), IFNAMSIZ - 1);
  if (ioctl(fd, SIOCGIFHWADDR, &link) < 0) return errno;
  if (link.ifr_hwaddr.sa_family != ARPHRD_CAN) return EPROTOTYPE;
  if (ioctl(fd, SIOCGIFFLAGS, &link) < 0) return errno;
  if (!(link.ifr_flags & IFF_UP)) return ENETDOWN;
  if (ioctl(fd, SIOCGIFINDEX, &link) < 0) return errno;
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = link.ifr_ifindex;
  const int enabled = 1;
  const can_err_mask_t mask = CAN_ERR_TX_TIMEOUT | CAN_ERR_CRTL | CAN_ERR_ACK | CAN_ERR_BUSOFF | CAN_ERR_RESTARTED;
  if ((can_fd && setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enabled, sizeof(enabled)) < 0) ||
      setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &mask, sizeof(mask)) < 0 ||
      setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0 ||
      bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) return errno;
  return 0;
}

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
    : motor(device), name(std::move(joint)), position_interface(name + "/position"), motor_per_joint(ratio), kp(p), kd(d),
      refresh(openarm::damiao_motor::CanPacketEncoder::create_refresh_command(motor)) {
  measured.position = measured.velocity = measured.effort = std::numeric_limits<double>::quiet_NaN();
  hold(0.0);
}

void MotorAxis::hold(double position) { command = {kp, kd, position, 0.0, 0.0}; }

MotorBus::MotorBus(std::string interface, bool can_fd, openarm::canbus::BusStatus& bus_status,
                   std::chrono::milliseconds timeout, TimeoutAction action, int missing_warning_cycles, rclcpp::Logger logger)
    : interface_(std::move(interface)), can_fd_(can_fd), bus_status_(bus_status), timeout_(timeout), action_(action),
      logger_(std::move(logger)), missing_warning_cycles_(missing_warning_cycles), decode_buffer_(8) {
  for (auto& stamp : feedback_at_) stamp.store(Clock::now().time_since_epoch().count());
}

MotorBus::MotorBus(int fd, bool can_fd, openarm::canbus::BusStatus& bus_status,
                   std::chrono::milliseconds timeout, TimeoutAction action, int missing_warning_cycles)
    : MotorBus({}, can_fd, bus_status, timeout, action, missing_warning_cycles, rclcpp::get_logger("OpenArmHW")) {
  fd_ = fd;
  const int enabled = 1;
  if (setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0)
    throw std::system_error(errno, std::generic_category(), "SO_TIMESTAMPNS");
}

MotorBus::~MotorBus() {
  exiting_ = true;
  if (worker_.joinable()) worker_.join();
  if (!interface_.empty() && fd_ >= 0) close(fd_);
}

bool MotorBus::open_port() {
  const auto now = Clock::now();
  if (now >= next_open_) {
    const int fd = socket(AF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    const int error = fd < 0 ? errno : bind_port(fd, interface_, can_fd_);
    if (!error) {
      fd_ = fd;
      for (size_t i = 0; i < axes.size(); ++i) {
        feedback_at_[i].store(now.time_since_epoch().count());
        axes[i].last_warning_cycle = read_cycle_;
      }
      if (std::exchange(port_error_, 0)) {
        report(Event::PortRecovered, 0);
        begin_disable();  // A disconnected drive may still be powered.
      }
      return true;
    }
    if (fd >= 0) close(fd);
    if (!port_unavailable(error)) {
      report(Event::PortOpenError, 0, error);
      return false;
    }
    if (!port_error_) {
      report(Event::PortOffline, 0, error);
      last_port_report_ = read_cycle_;
    }
    port_error_ = error;
    next_open_ = now + 100ms;
  }
  if (read_cycle_ - last_port_report_ >= missing_warning_cycles_) {
    report(Event::PortOffline, 0, port_error_);
    last_port_report_ = read_cycle_;
  }
  return true;
}

void MotorBus::record_port_error(int error) {
  if (interface_.empty()) return;
  if (port_unavailable(error)) port_error_ = error;
  if (error == EINVAL) {
    // An unregistered RAW socket can report EINVAL on send after its pending ENODEV was consumed.
    sockaddr_can bound{};
    socklen_t len = sizeof(bound);
    if (getsockname(fd_, reinterpret_cast<sockaddr*>(&bound), &len) == 0 && !bound.can_ifindex)
      port_error_ = ENODEV;
  }
}

void MotorBus::port_lost() {
  close(fd_);
  fd_ = -1;
  active_ = false;
  revoked_ = true;
  bus_off_ = lost_enable_ = false;
  rx_error_ = 0;
  const auto now = Clock::now();
  const double unknown = std::numeric_limits<double>::quiet_NaN();
  for (auto& axis : axes) {
    axis.last_sample.reset();
    axis.measured = {unknown, unknown, unknown};
    axis.disabled_confirmed = axis.timed_out = axis.tx_fault = false;
    axis.tx_failure.reset();
    axis.next_enable = {};
    axis.enable_deadline = {};
  }
  next_open_ = now + 100ms;
  last_port_report_ = read_cycle_;
  report(Event::PortOffline, 0, port_error_);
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
  if (port_error_) return port_error_;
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
  record_port_error(error);
  return error;
}

void MotorBus::report(Event event, size_t axis, int detail) {
  if (!diagnostics_.push({event, axis, detail})) ++dropped_;
}

void MotorBus::log_diagnostics() {
  static constexpr const char* descriptions[]{"motor status", "feedback timeout", "feedback recovered",
      "ENABLED confirmation timeout", "enable send errno", "persistent send error", "receive errno", "CAN bus-off", "nonfinite MIT command"};
  const int missing = activation_failure_.exchange(-1);
  if (missing == -3) {
    RCLCPP_WARN(logger_, "Activation refused, waiting for motion controllers to release position interfaces");
  } else if (missing == -2) {
    RCLCPP_WARN(logger_, "Activation refused until the disable transition is resolved (unmatched %lu, last ID 0x%X)",
                 unmatched_.load(), last_unmatched_.load());
  } else if (missing >= 0) {
    std::string names;
    for (size_t i = 0; i < axes.size(); ++i) {
      if (missing & (1 << i)) {
        if (!names.empty()) names += ", ";
        names += axes[i].name;
      }
    }
    RCLCPP_WARN(logger_, "Activation refused, missing fresh/ready feedback: [%s], unmatched %lu, last ID 0x%X",
                 names.c_str(), unmatched_.load(), last_unmatched_.load());
  }
  Diagnostic d;
  for (int i = 0; i < 8 && diagnostics_.pop(d); ++i) {
    if (d.event == Event::PortOffline || d.event == Event::PortOpenError) {
      RCLCPP_ERROR(logger_, "CAN port %s %s: %s (errno %d)", interface_.c_str(),
                   d.event == Event::PortOffline ? "offline" : "open failed", strerror(d.detail), d.detail);
    } else if (d.event == Event::PortRecovered) {
      RCLCPP_INFO(logger_, "CAN port %s reconnected, requesting DISABLED feedback", interface_.c_str());
    } else {
      const auto& axis = axes[d.axis];
      RCLCPP_WARN(logger_, "%s: %s (%d), motor ID 0x%02X", axis.name.c_str(),
                  descriptions[static_cast<int>(d.event)], d.detail, axis.motor.get_send_can_id());
    }
  }
  if (auto dropped = dropped_.exchange(0)) RCLCPP_WARN(logger_, "Dropped %lu diagnostics", dropped);
  const auto count = unmatched_.load();
  if (count != logged_unmatched_) {
    logged_unmatched_ = count;
    RCLCPP_WARN(logger_, "Unmatched frames: %lu, last CAN ID 0x%X", count, last_unmatched_.load());
  }
}

MotorBus::Feedback MotorBus::feedback() const {
  if (disabling() || port_error_ || fd_ < 0) return {DriveState::UNCONFIRMED, static_cast<uint8_t>((1u << axes.size()) - 1)};
  const auto now = Clock::now();
  uint8_t missing = 0;
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto& axis = axes[i];
    const bool confirmed = active_ ? axis.status == 1 && axis.enable_deadline == Clock::time_point{}
                                   : axis.status == 0;
    if (!axis.last_sample || now - *axis.last_sample > timeout_ || !confirmed) missing |= 1u << i;
  }
  if (active_) return {missing ? DriveState::ENABLING : DriveState::ENABLED, missing};
  return {missing ? DriveState::UNCONFIRMED : DriveState::DISABLED, missing};
}

bool MotorBus::activate() {
  if (disabling()) {
    activation_failure_.store(-2);
    return false;
  }
  if (fd_ < 0 || port_error_) return false;
  if (active_) return true;
  // Controllers from the previous session must release their references before rearming.
  if (claimed_positions_) {
    activation_failure_.store(-3);
    return false;
  }
  if (disable_fault_) {
    activation_failure_.store(-2);
    return false;
  }
  const bool received = receive(Phase::Activating);
  if (port_error_) return false;
  const auto now = Clock::now();
  int missing = 0;
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto& axis = axes[i];
    if (!axis.last_sample || now - *axis.last_sample > timeout_ ||
        axis.status != 0) {
      missing |= 1 << i;
    }
  }
  if (!received || missing || (bus_off_ && action_ == TimeoutAction::Stop)) {
    activation_failure_.store(missing);
    if (!received || bus_off_ || std::any_of(axes.begin(), axes.end(), [](const auto& axis) {
          return axis.last_sample && axis.status != 0;
        })) begin_disable();
    return false;
  }
  revoked_ = false;
  for (auto& axis : axes) {
    axis.hold(axis.measured.position);
    const auto sent = std::chrono::system_clock::now();
    const int error = send(axis.motor.get_send_can_id(), enable.data(), enable.size());
    if (port_error_) return false;
    if (error) {
      report(Event::EnableSend, &axis - axes.data(), error);
      activation_failure_.store(1 << (&axis - axes.data()));
      deactivate();
      return false;
    }
    axis.enable_sent = sent;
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
  // A fast peer can answer before the send syscall returns.
  const auto sent = std::chrono::system_clock::now();
  axis.disable_errno = send(axis.motor.get_send_can_id(), disable.data(), disable.size());
  ++axis.disable_attempts;
  if (axis.disable_errno) ++axis.disable_failures;
  if (!axis.disable_errno && axis.disable_sent == std::chrono::system_clock::time_point{})
    axis.disable_sent = sent;
}

void MotorBus::request_disable() {
  if (!disabling() && fd_ >= 0 && !port_error_) begin_disable();
}

void MotorBus::deactivate() {
  if (!revoked_) request_disable();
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
    if (port_error_) return;
  }
  disabling_.store(true);
}

void MotorBus::service_disable() {
  if (!disabling()) return;
  if (!receive(Phase::Disabling)) disable_fault_ = true;
  if (port_error_) {
    disabling_.store(false);
    return;
  }
  const auto now = Clock::now();
  bool complete = true;
  for (auto& axis : axes) {
    if (!axis.disabled_confirmed) {
      complete = false;
      if (now >= next_disable_ && now < disable_deadline_) send_disable(axis);
    }
  }
  if (port_error_) {
    disabling_.store(false);
    return;
  }
  if (now >= next_disable_) next_disable_ = now + 10ms;
  if (!complete && now < disable_deadline_) return;
  for (auto& axis : axes) {
    if (axis.disabled_confirmed) {
      feedback_at_[&axis - axes.data()].store(now.time_since_epoch().count());
      RCLCPP_INFO(logger_, "%s DISABLED confirmed, sends=%u failures=%u last_errno=%d", axis.name.c_str(),
                  axis.disable_attempts, axis.disable_failures, axis.disable_errno);
    } else {
      RCLCPP_WARN(logger_, "%s DISABLED unconfirmed, sends=%u failures=%u last_errno=%d", axis.name.c_str(),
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
  const size_t i = &axis - axes.data();
  // A confirmed drive receives no more disable retries until regular polling resumes.
  const auto last_seen = phase == Phase::Disabling && axis.disabled_confirmed ? Clock::time_point::max() : now - age;
  feedback_at_[i].store(last_seen.time_since_epoch().count(), std::memory_order_relaxed);
  if (phase == Phase::Disabling) return true;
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
  // An already-powered axis may appear at startup or reconnect while output is inhibited.
  if (phase == Phase::Inactive && axis.status == 1 && now >= axis.next_enable) {
    send_disable(axis);
    axis.next_enable = now + 10ms;
  }
  if (phase != Phase::Active) return true;
  if (axis.timed_out) report(Event::Recovered, i);
  axis.timed_out = false;
  if (axis.status > 1 && action_ == TimeoutAction::Stop) return false;
  if (axis.status == 1 && stamp >= axis.enable_sent && *axis.last_sample <= axis.enable_deadline)
    axis.enable_deadline = {};
  if (axis.status == 0) {
    if (axis.enable_deadline == Clock::time_point{}) {
      lost_enable_ = true;  // A previously confirmed drive reset. Re-arming requires a new request.
    } else if (now >= axis.next_enable && now < axis.enable_deadline) {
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
      record_port_error(error);
      if (port_error_) return true;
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
    if (port_error_) break;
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

void MotorBus::report_missing_feedback(Clock::time_point now) {
  for (size_t i = 0; i < axes.size(); ++i) {
    auto& axis = axes[i];
    const Clock::time_point last_seen{Clock::duration{feedback_at_[i].load(std::memory_order_relaxed)}};
    if (last_seen >= now - timeout_) continue;
    const bool first_running_timeout = active_ && !axis.timed_out;
    if (first_running_timeout || read_cycle_ - axis.last_warning_cycle >= missing_warning_cycles_) {
      report(Event::Timeout, i);
      axis.last_warning_cycle = read_cycle_;
    }
  }
}

bool MotorBus::read(bool control_cycle) {
  if (control_cycle) ++read_cycle_;
  if (disabling()) {
    report_missing_feedback(Clock::now());
    return true;
  }
  if (std::exchange(disable_fault_, false)) return false;
  if (fd_ < 0) {
    if (!open_port()) return false;
    if (fd_ < 0 || disabling()) return true;
  }
  const bool ok = port_error_ || read_feedback();
  if (!disabling() && port_error_) port_lost();
  return ok;
}

bool MotorBus::read_feedback() {
  if (!receive(active_ ? Phase::Active : Phase::Inactive)) {
    deactivate();
    return false;
  }
  if (port_error_) return true;
  if (std::exchange(lost_enable_, false)) {
    deactivate();
    return true;
  }
  const auto now = Clock::now();
  report_missing_feedback(now);
  if (!active_) {
    if (now >= next_refresh_) {
      for (auto& axis : axes) {
        const auto& query = axis.refresh;
        const int error = send(query.send_can_id, query.data.data(), query.data.size());
        if (port_error_) return true;
        // An unacknowledged query can fill the CAN transmit queue on an empty bus.
        if (error != ENOBUFS && error != EAGAIN && !track_send(axis, error, now)) return false;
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
      if (action_ == TimeoutAction::Stop) { deactivate(); return true; }
    }
    if (axis.enable_deadline != Clock::time_point{} && now >= axis.enable_deadline) {
      report(Event::EnableTimeout, i);
      deactivate();
      return true;
    }
  }
  return true;
}

bool MotorBus::write() {
  if (!active_ || port_error_) return true;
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
    const int error = send(axis.motor.get_send_can_id(), payload.data(), payload.size());
    if (port_error_) {
      port_lost();
      return true;
    }
    if (!track_send(axis, error, now)) return false;
  }
  return true;
}

void MotorBus::release(const std::vector<std::string>& start, const std::vector<std::string>& stop) {
  for (size_t i = 0; i < axes.size(); ++i) {
    const auto& position = axes[i].position_interface;
    if (std::find(stop.begin(), stop.end(), position) != stop.end()) claimed_positions_ &= ~(1u << i);
    if (std::find(start.begin(), start.end(), position) != start.end()) claimed_positions_ |= 1u << i;
  }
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
