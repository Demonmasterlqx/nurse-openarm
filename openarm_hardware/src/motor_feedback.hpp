// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <chrono>
#include <optional>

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

}  // namespace openarm_hardware
