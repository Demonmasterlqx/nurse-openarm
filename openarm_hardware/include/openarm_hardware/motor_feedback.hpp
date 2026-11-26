// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

#include <openarm/damiao_motor/dm_motor_device.hpp>

namespace openarm_hardware {

// In STATE mode the driver counts a matched reply before decoding its payload.
inline bool received_state(const openarm::damiao_motor::MotorLinkStats& before,
                           const openarm::damiao_motor::MotorLinkStats& now) {
  return now.responses - before.responses > now.malformed_frames - before.malformed_frames;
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
