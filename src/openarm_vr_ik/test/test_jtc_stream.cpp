// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <joint_trajectory_controller/trajectory.hpp>

TEST(VrStream, FirstPointReversalAndHold) {
  using namespace joint_trajectory_controller;
  using trajectory_msgs::msg::JointTrajectory;
  using trajectory_msgs::msg::JointTrajectoryPoint;
  rclcpp::Time time(1, 0, RCL_ROS_TIME);
  JointTrajectoryPoint current;
  current.positions = {0.0};
  current.velocities = {0.0};
  current.accelerations = {0.0};
  // Replace a positive segment while moving, then pause by holding the last reference.
  for (const double target : {0.004, -0.002, -0.002}) {
    auto msg = std::make_shared<JointTrajectory>();
    auto &point = msg->points.emplace_back();
    point.positions = {target};
    point.time_from_start = rclcpp::Duration::from_seconds(0.010);
    Trajectory segment(msg);
    segment.set_point_before_trajectory_msg(time, current);
    auto start = segment.begin(), end = segment.end();
    JointTrajectoryPoint sample, next;
    const double speed = (target - current.positions[0]) / 0.01;
    for (int ms = 0; ms <= 20; ++ms) {
      ASSERT_TRUE(segment.sample(time + rclcpp::Duration::from_seconds(ms * 0.001),
        interpolation_methods::InterpolationMethod::VARIABLE_DEGREE_SPLINE, sample, start, end));
      EXPECT_NEAR(sample.positions[0], ms >= 10 ? target : current.positions[0] + speed * ms * 0.001, 1e-12);
      EXPECT_NEAR(sample.velocities[0], ms >= 10 ? 0.0 : speed, 1e-12);
      if (ms == 2) next = sample;
    }
    current = next;
    time += rclcpp::Duration::from_seconds(0.002);
  }
}
