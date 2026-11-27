// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <cstdint>

#include <gtest/gtest.h>
#include "openarm_hardware/motor_feedback.hpp"

TEST(MotorFeedback, MissingFreshAndExpiredReplies) {
  using namespace std::chrono_literals;
  openarm::damiao_motor::MotorLinkStats link;
  EXPECT_TRUE(link.is_stale(20ms));
  link.responses = 1;
  link.last_response = std::chrono::steady_clock::now();
  EXPECT_FALSE(link.is_stale(20ms));
  link.last_response -= 25ms;
  EXPECT_TRUE(link.is_stale(20ms));
  EXPECT_GE(link.since_last_response(), 25ms);
}

TEST(MotorFeedback, IdleAfterHomingDoesNotConsumeTheFirstReplyWindow) {
  using namespace std::chrono_literals;
  using openarm_hardware::first_reply_window_elapsed;
  const std::chrono::steady_clock::time_point homed{};
  const auto first_write = homed + 2s;
  EXPECT_FALSE(first_reply_window_elapsed(std::nullopt, homed + 21ms, 20ms));
  EXPECT_FALSE(first_reply_window_elapsed(std::nullopt, first_write, 20ms));
  EXPECT_FALSE(first_reply_window_elapsed(first_write, first_write + 20ms, 20ms));
  EXPECT_TRUE(first_reply_window_elapsed(first_write, first_write + 21ms, 20ms));
}

namespace openarm_hardware {

TEST(MotorFeedback, ConvertsGripperFeedbackInBothJointCoordinates) {
  struct SampleMotor : openarm::damiao_motor::Motor {
    using Motor::Motor;
    using Motor::update_state;
  } motor(openarm::damiao_motor::MotorType::DM4310, 8, 24);
  motor.update_state(-0.5236, -2.38, -0.5, 25, 26);
  const auto finger = gripper_joint_state(motor, PARALLEL_MOTOR_RAD_PER_M);
  EXPECT_DOUBLE_EQ(finger.position, 0.022);
  EXPECT_DOUBLE_EQ(finger.velocity, 0.1);
  EXPECT_DOUBLE_EQ(finger.effort, 11.9);
  const auto pinch = gripper_joint_state(motor, 1.0);
  EXPECT_DOUBLE_EQ(pinch.position, -0.5236);
  EXPECT_DOUBLE_EQ(pinch.velocity, -2.38);
  EXPECT_DOUBLE_EQ(pinch.effort, -0.5);
}

constexpr std::uint8_t DISABLED = 0x0;
constexpr std::uint8_t ENABLED = 0x1;
constexpr std::uint8_t OVERCURRENT = 0xA;

TEST(MotorFeedback, ReenablesOnlyOnAFreshDisabledReply) {
  using namespace std::chrono_literals;
  const std::chrono::steady_clock::time_point start{};
  const ReenableHistory active{10};
  EXPECT_FALSE(on_motor_status(active, DISABLED, 10, start).enable);
  EXPECT_FALSE(on_motor_status(active, ENABLED, 11, start).enable);
  EXPECT_FALSE(on_motor_status(active, OVERCURRENT, 11, start).enable);
  const auto disabled = on_motor_status(active, DISABLED, 11, start);
  EXPECT_TRUE(disabled.enable);
  EXPECT_EQ(disabled.history.count, 1u);
  EXPECT_EQ(disabled.history.responses, 11u);
}

TEST(MotorFeedback, ReenableIsRateLimitedPerMotor) {
  using namespace std::chrono_literals;
  const std::chrono::steady_clock::time_point start{};
  const auto first = on_motor_status({10}, DISABLED, 11, start);
  ASSERT_TRUE(first.enable);
  const auto early = on_motor_status(first.history, DISABLED, 12, start + 99ms);
  EXPECT_FALSE(early.enable);
  EXPECT_TRUE(on_motor_status({10}, DISABLED, 11, start + 99ms).enable);
  const auto again = on_motor_status(early.history, DISABLED, 13, start + REENABLE_INTERVAL);
  EXPECT_TRUE(again.enable);
  EXPECT_EQ(again.history.count, 2u);
  EXPECT_FALSE(on_motor_status(again.history, ENABLED, 14, start + 1s).enable);
}

TEST(MotorFeedback, AcceptsOnlyWarnAndStop) {
  EXPECT_EQ(parse_timeout_action("warn"), TimeoutAction::Warn);
  EXPECT_EQ(parse_timeout_action("stop"), TimeoutAction::Stop);
  EXPECT_FALSE(parse_timeout_action("ignore"));
}

TEST(MotorFeedback, StopReturnsErrorOnTheFirstTimeout) {
  EXPECT_EQ(on_feedback_timeout(TimeoutAction::Stop, {}, 1, {}).result, TimeoutResult::Error);
}

TEST(MotorFeedback, WarnCountsOutagesAndThrottlesEachJointIndependently) {
  using namespace std::chrono_literals;
  const std::chrono::steady_clock::time_point start{};
  auto first = on_feedback_timeout(TimeoutAction::Warn, {}, 10, start);
  EXPECT_EQ(first.result, TimeoutResult::Warn);
  EXPECT_EQ(first.history.count, 1u);
  auto repeated = on_feedback_timeout(TimeoutAction::Warn, first.history, 10, start + 500ms);
  EXPECT_EQ(repeated.result, TimeoutResult::Continue);
  EXPECT_EQ(repeated.history.count, 1u);
  auto other_joint = on_feedback_timeout(TimeoutAction::Warn, {}, 3, start + 500ms);
  EXPECT_EQ(other_joint.result, TimeoutResult::Warn);
  EXPECT_EQ(other_joint.history.count, 1u);
  auto after_reply = on_feedback_timeout(TimeoutAction::Warn, repeated.history, 11, start + 999ms);
  EXPECT_EQ(after_reply.result, TimeoutResult::Continue);
  EXPECT_EQ(after_reply.history.count, 2u);
  auto reminder = on_feedback_timeout(TimeoutAction::Warn, after_reply.history, 11, start + 1s);
  EXPECT_EQ(reminder.result, TimeoutResult::Warn);
  EXPECT_EQ(reminder.history.count, 2u);
  EXPECT_EQ(on_feedback_timeout(TimeoutAction::Warn, reminder.history, 11, start + 1001ms).result,
            TimeoutResult::Continue);
}

}  // namespace openarm_hardware
