// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <openarm/damiao_motor/dm_motor_device.hpp>

namespace openarm_hardware {

// In STATE mode the driver counts a matched reply before decoding its payload.
inline bool received_state(const openarm::damiao_motor::MotorLinkStats& before,
                           const openarm::damiao_motor::MotorLinkStats& now) {
  return now.responses - before.responses > now.malformed_frames - before.malformed_frames;
}

}  // namespace openarm_hardware
