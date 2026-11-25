// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "feedforward.hpp"

namespace openarm_mit_controller {
TEST(Feedforward, FrictionUsesOffsetAndSignedVelocity) {
  EXPECT_DOUBLE_EQ(Friction(0.0, 3.0, 4.0, 0.5, -0.2), -0.2);
  EXPECT_NEAR(Friction(2.0, 3.0, 4.0, 0.5, -0.2), 2.79211031, 1e-8);
  EXPECT_NEAR(Friction(-2.0, 3.0, 4.0, 0.5, -0.2), -3.19211031, 1e-8);
}
TEST(Feedforward, ClampAfterSummingAllTerms) {
  EXPECT_DOUBLE_EQ(Feedforward(8.0, -5.0, 0.5, -1.0, 3.0), 2.5);
  EXPECT_DOUBLE_EQ(Feedforward(8.0, 1.0, 0.5, -1.0, 3.0), 3.0);
  EXPECT_DOUBLE_EQ(Feedforward(-8.0, 1.0, 0.5, -1.0, 3.0), -3.0);
  EXPECT_DOUBLE_EQ(Feedforward(8.0, 1.0, 0.5, -1.0, 0.0), 0.0);
}
}  // namespace openarm_mit_controller
