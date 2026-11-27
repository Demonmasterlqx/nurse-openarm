// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>

namespace openarm_gripper_controller::control {

inline double clamp_target(double target, double lower, double upper) {
  return std::clamp(target, lower, upper);
}

inline double rate_limit(double current, double target, double max_velocity,
                         double dt) {
  const double step = max_velocity * dt;
  return current + std::clamp(target - current, -step, step);
}

inline double position_command(double position, double target,
                               double allowed_error) {
  return position +
         std::clamp(target - position, -allowed_error, allowed_error);
}

inline double allowed_error(double max_effort, double stiffness,
                            double motor_per_joint_unit,
                            double max_position_error) {
  return max_effort > 0.0
             ? std::min(max_effort / (stiffness * motor_per_joint_unit),
                        max_position_error)
             : max_position_error;
}

// Joint-space effort that cancels motor-side Coulomb friction while the
// target leads the measurement.
inline double friction_effort(double target, double position, double breakaway,
                              double error_scale, double motor_per_joint_unit) {
  return breakaway * motor_per_joint_unit *
         std::tanh((target - position) / error_scale);
}

}  // namespace openarm_gripper_controller::control
