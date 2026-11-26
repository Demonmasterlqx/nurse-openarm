// SPDX-License-Identifier: Apache-2.0

#include <chrono>

#include <gtest/gtest.h>
#include "motor_feedback.hpp"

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
