// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cmath>
#include <string>

#include <rclcpp/parameter.hpp>
#include <tl/expected.hpp>

namespace openarm_mit_controller {

inline tl::expected<void, std::string> finite_scalar(const rclcpp::Parameter& param) {
  if (!std::isfinite(param.as_double())) return tl::unexpected("value must be finite");
  return {};
}

inline tl::expected<void, std::string> finite_elements(const rclcpp::Parameter& param) {
  for (double value : param.as_double_array()) {
    if (!std::isfinite(value)) return tl::unexpected("values must be finite");
  }
  return {};
}

inline tl::expected<void, std::string> finite_nonnegative_elements(const rclcpp::Parameter& param) {
  for (double value : param.as_double_array()) {
    if (!std::isfinite(value) || value < 0.0)
      return tl::unexpected("values must be finite and nonnegative");
  }
  return {};
}

inline tl::expected<void, std::string> finite_positive_elements(const rclcpp::Parameter& param) {
  for (double value : param.as_double_array()) {
    if (!std::isfinite(value) || value <= 0.0)
      return tl::unexpected("values must be finite and positive");
  }
  return {};
}

}  // namespace openarm_mit_controller
