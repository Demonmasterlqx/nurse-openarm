// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <algorithm>
#include <cmath>

namespace openarm_mit_controller {

inline double Friction(double velocity, double fc, double k, double fv,
                       double fo) {
  return fc * std::tanh(0.1 * k * velocity) + fv * velocity + fo;
}

inline double StaticFriction(double error, double breakaway, double error_scale) {
  return breakaway * std::tanh(error / error_scale);
}

inline double Feedforward(double gravity, double coriolis, double friction,
                          double inertia, double limit) {
  return std::clamp(gravity + coriolis + friction + inertia, -limit, limit);
}

}  // namespace openarm_mit_controller
