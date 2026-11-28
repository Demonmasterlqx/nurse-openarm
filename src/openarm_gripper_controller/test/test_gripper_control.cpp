// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "gripper_control.hpp"

using openarm_gripper_controller::control::allowed_error;
using openarm_gripper_controller::control::clamp_target;
using openarm_gripper_controller::control::friction_effort;
using openarm_gripper_controller::control::position_command;
using openarm_gripper_controller::control::rate_limit;

TEST(GripperControl, ClampsTargetAndRateLimits) {
  EXPECT_DOUBLE_EQ(clamp_target(2.0, -1.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(rate_limit(0.0, 1.0, 2.0, 0.1), 0.2);
  EXPECT_DOUBLE_EQ(rate_limit(1.0, 0.0, 2.0, 0.1), 0.8);
}

TEST(GripperControl, LimitsCommandAroundMeasuredPosition) {
  EXPECT_DOUBLE_EQ(position_command(0.2, 0.8, 0.1), 0.3);
  EXPECT_DOUBLE_EQ(position_command(0.2, 0.0, 0.1), 0.1);
}

TEST(GripperControl, ConvertsEffortToAllowedError) {
  EXPECT_DOUBLE_EQ(allowed_error(0.0, 5.0, 1.0, 0.2), 0.2);
  EXPECT_DOUBLE_EQ(allowed_error(0.5, 5.0, 1.0, 0.2), 0.1);
  EXPECT_DOUBLE_EQ(allowed_error(2.0, 5.0, 1.0, 0.2), 0.2);
  EXPECT_DOUBLE_EQ(allowed_error(2.0, 5.0, 23.8, 0.2), 2.0 / (5.0 * 23.8));
}

TEST(GripperControl, FrictionEffortFollowsTargetLead) {
  EXPECT_DOUBLE_EQ(friction_effort(0.01, 0.01, 0.5, 0.0005, 23.8), 0.0);
  EXPECT_NEAR(friction_effort(0.02, 0.01, 0.5, 0.0005, 23.8), 0.5 * 23.8, 1e-9);
  EXPECT_NEAR(friction_effort(0.0, 0.01, 0.5, 0.0005, 23.8), -0.5 * 23.8, 1e-9);
  EXPECT_DOUBLE_EQ(friction_effort(0.0105, 0.01, 0.5, 0.0005, 23.8),
                   0.5 * 23.8 * std::tanh(1.0));
}

TEST(GripperControl, FrictionUsesRemainingMotorTorque) {
  const double ratio = 23.8, stiffness = 5.0, cap = 0.1;
  for (double sign : {-1.0, 1.0}) {
    const double error = sign * 0.0005;
    const double feedforward = friction_effort(error, 0.0, 0.5, 0.0005, ratio);
    const double limited = openarm_gripper_controller::control::limit_friction_effort(
        feedforward, error, cap, stiffness, ratio);
    EXPECT_NEAR(stiffness * ratio * error + limited / ratio, sign * cap, 1e-12);
  }
}
