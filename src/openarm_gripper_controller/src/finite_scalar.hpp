// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cmath>
#include <string>

#include <rclcpp/parameter.hpp>
#include <tl/expected.hpp>

namespace openarm_gripper_controller {

inline tl::expected<void, std::string> finite_scalar(const rclcpp::Parameter& param) {
  if (!std::isfinite(param.as_double())) return tl::unexpected("value must be finite");
  return {};
}

}  // namespace openarm_gripper_controller
