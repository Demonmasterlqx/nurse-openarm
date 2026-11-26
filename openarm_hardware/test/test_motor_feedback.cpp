// SPDX-License-Identifier: Apache-2.0

#include <chrono>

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

TEST(MotorFeedback, HomingNeedsANewDecodedState) {
  openarm::damiao_motor::MotorLinkStats before;
  before.responses = 10;
  auto link = before;
  EXPECT_FALSE(openarm_hardware::received_state(before, link));
  ++link.responses;
  ++link.malformed_frames;
  EXPECT_FALSE(openarm_hardware::received_state(before, link));
  ++link.responses;
  EXPECT_TRUE(openarm_hardware::received_state(before, link));
}

namespace openarm_hardware {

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
