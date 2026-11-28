// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "arm_dynamics.hpp"
#include "feedforward.hpp"

namespace openarm_mit_controller {
TEST(Feedforward, FrictionUsesOffsetAndSignedVelocity) {
  EXPECT_DOUBLE_EQ(Friction(0.0, 3.0, 4.0, 0.5, -0.2), -0.2);
  EXPECT_NEAR(Friction(2.0, 3.0, 4.0, 0.5, -0.2), 2.79211031, 1e-8);
  EXPECT_NEAR(Friction(-2.0, 3.0, 4.0, 0.5, -0.2), -3.19211031, 1e-8);
}
TEST(Feedforward, StaticFrictionFollowsErrorAndSharesEffortCap) {
  EXPECT_DOUBLE_EQ(StaticFriction(0, 0.8, 0.005), 0);
  EXPECT_NEAR(StaticFriction(0.005, 0.8, 0.005), 0.6092753, 1e-7);
  for (double sign : {-1.0, 1.0}) {
    const double friction = StaticFriction(sign * 0.25, 0.8, 0.005);
    EXPECT_DOUBLE_EQ(friction, sign * 0.8);
    EXPECT_DOUBLE_EQ(Feedforward(sign * 0.4, 0, friction, 0, 1), sign);
  }
}
TEST(Feedforward, ClampAfterSummingAllTerms) {
  EXPECT_DOUBLE_EQ(Feedforward(8.0, -5.0, 0.5, -1.0, 3.0), 2.5);
  EXPECT_DOUBLE_EQ(Feedforward(8.0, 1.0, 0.5, -1.0, 3.0), 3.0);
  EXPECT_DOUBLE_EQ(Feedforward(-8.0, 1.0, 0.5, -1.0, 3.0), -3.0);
  EXPECT_DOUBLE_EQ(Feedforward(8.0, 1.0, 0.5, -1.0, 0.0), 0.0);
}
TEST(Feedforward, OnlyEnabledDynamicsTermsAreComputed) {
  KDL::Chain chain;
  chain.addSegment(KDL::Segment(KDL::Joint(KDL::Joint::RotY), KDL::Frame::Identity(),
                                KDL::RigidBodyInertia(1.0, KDL::Vector(1, 0, 0))));
  ArmDynamics model(chain);
  model.gravity(0) = model.coriolis(0) = model.mass(0, 0) = 42.0;
  model.compute(false, false, false);
  EXPECT_EQ(model.gravity(0), 42.0);
  EXPECT_EQ(model.coriolis(0), 42.0);
  EXPECT_EQ(model.mass(0, 0), 42.0);
  model.compute(true, false, false);
  EXPECT_DOUBLE_EQ(model.gravity(0), -9.81);
  EXPECT_EQ(model.coriolis(0), 42.0);
  EXPECT_EQ(model.mass(0, 0), 42.0);
  model.compute(false, true, true);
  EXPECT_DOUBLE_EQ(model.coriolis(0), 0.0);
  EXPECT_DOUBLE_EQ(model.mass(0, 0), 1.0);
}
}  // namespace openarm_mit_controller
