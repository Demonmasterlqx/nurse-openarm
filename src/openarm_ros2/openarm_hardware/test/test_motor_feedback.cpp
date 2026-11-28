// SPDX-License-Identifier: Apache-2.0

#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <future>

#include <gtest/gtest.h>
#include <openarm/damiao_motor/dm_motor_device.hpp>
#include <rcpputils/scope_exit.hpp>
#include <rcutils/logging.h>

#include "openarm_hardware/motor_feedback.hpp"
#include "openarm_hardware/openarm_simple_hardware.hpp"

namespace {
thread_local size_t* allocation_count = nullptr;
}

// Interpose glibc so both std::vector allocations and SDK mallocs are counted.
extern "C" void* __libc_malloc(size_t) noexcept;
extern "C" void* __libc_calloc(size_t, size_t) noexcept;
extern "C" void* __libc_realloc(void*, size_t) noexcept;
extern "C" void* malloc(size_t size) noexcept {
  if (allocation_count) ++*allocation_count;
  return __libc_malloc(size);
}
extern "C" void* calloc(size_t count, size_t size) noexcept {
  if (allocation_count) ++*allocation_count;
  return __libc_calloc(count, size);
}
extern "C" void* realloc(void* ptr, size_t size) noexcept {
  if (allocation_count) ++*allocation_count;
  return __libc_realloc(ptr, size);
}

namespace openarm_hardware {
namespace {
using namespace std::chrono_literals;
using namespace openarm::damiao_motor;

TEST(MotorFeedback, MissingFreshAndExpiredReplies) {
  MotorLinkStats link;
  EXPECT_TRUE(link.is_stale(20ms));
  link.responses = 1;
  link.last_response = Clock::now();
  EXPECT_FALSE(link.is_stale(20ms));
  link.last_response -= 25ms;
  EXPECT_TRUE(link.is_stale(20ms));
  EXPECT_GE(link.since_last_response(), 25ms);
}

TEST(MotorFeedback, AcceptsOnlyWarnAndStop) {
  EXPECT_EQ(parse_timeout_action("warn"), TimeoutAction::Warn);
  EXPECT_EQ(parse_timeout_action("stop"), TimeoutAction::Stop);
  EXPECT_FALSE(parse_timeout_action("ignore"));
}

TEST(MotorFeedback, GripperTransmissionRequiresKnownType) {
  EXPECT_EQ(gripper_transmission("pinch_gripper", true), 1.0);
  EXPECT_EQ(gripper_transmission("parallel_link", true), PARALLEL_MOTOR_RAD_PER_M);
  EXPECT_FALSE(gripper_transmission("pinch_griper", true));
  EXPECT_FALSE(gripper_transmission("", true));
  EXPECT_TRUE(gripper_transmission("", false));  // Tool-less URDF.
}

TEST(MotorFeedback, UnknownGripperFailsHardwareInitialization) {
  hardware_interface::HardwareInfo info;
  info.type = "system";
  info.hardware_parameters = {{"hand", "true"}, {"ee_type", "pinch_griper"}, {"can_interface", "unused"}};
  OpenArmHW hardware;
  EXPECT_EQ(hardware.on_init(info), hardware_interface::CallbackReturn::ERROR);
}

std::vector<std::string> messages;
rcutils_logging_output_handler_t captureMessages() {
  EXPECT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
  messages.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler([](const rcutils_log_location_t*, int, const char*,
                                        rcutils_time_point_value_t, const char* fmt, va_list* args) {
    char text[256];
    std::vsnprintf(text, sizeof(text), fmt, *args);
    messages.emplace_back(text);
  });
  return previous;
}

class MotorFeedbackBus : public testing::Test {
 protected:
  void SetUp() override { ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, fd), 0); }
  void TearDown() override {
    close(fd[0]);
    close(fd[1]);
  }
  void configure(TimeoutAction action, size_t count = 2, bool can_fd = true,
                 double hand_ratio = PARALLEL_MOTOR_RAD_PER_M) {
    fd_mode = can_fd;
    bus.emplace(fd[0], can_fd, stats, 20ms, action);
    motors.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      const auto type = i < 2 ? MotorType::DM8009 : i < 4 ? MotorType::DM4340 : MotorType::DM4310;
      motors.emplace_back(type, i + 1, 0x11 + i);
      bus->axes.emplace_back(motors.back(), "joint" + std::to_string(i + 1),
                             i == ARM_DOF ? hand_ratio : 1.0, 30.0 + i, 0.3 + i * 0.1);
    }
  }
  static uint16_t startAngleCode(size_t index) {
    return index % 2 ? 0x4450 + index : 0xabcd - index;
  }
  static canfd_frame feedback(size_t index, unsigned status, uint16_t q) {
    canfd_frame frame{};
    frame.can_id = 0x11 + index;
    frame.len = 8;
    frame.data[0] = (status << 4) | (index + 1);
    frame.data[1] = q >> 8;
    frame.data[2] = q & 0xff;
    frame.data[3] = 0x45;
    frame.data[4] = 0x67;
    frame.data[5] = 0x89;
    return frame;
  }
  static canfd_frame feedback(size_t index, unsigned status = 1) {
    return feedback(index, status, startAngleCode(index));
  }
  void inject(const canfd_frame& frame) {
    const int mtu = fd_mode ? CANFD_MTU : CAN_MTU;
    ASSERT_EQ(send(fd[1], &frame, mtu, 0), mtu);
  }
  void replyAll() {
    for (size_t i = 0; i < motors.size(); ++i) inject(feedback(i));
  }
  void expectPacket(const CANPacket& expected) {
    pollfd socket{fd[1], POLLIN, 0};
    ASSERT_EQ(poll(&socket, 1, 500), 1);
    canfd_frame frame{};
    ASSERT_EQ(recv(fd[1], &frame, sizeof(frame), 0), fd_mode ? CANFD_MTU : CAN_MTU);
    EXPECT_EQ(frame.can_id, expected.send_can_id);
    EXPECT_EQ(frame.flags, fd_mode ? CANFD_BRS : 0);
    ASSERT_EQ(frame.len, expected.data.size());
    EXPECT_TRUE(std::equal(expected.data.begin(), expected.data.end(), frame.data));
  }
  void expectSilent() {
    canfd_frame frame{};
    EXPECT_EQ(recv(fd[1], &frame, sizeof(frame), 0), -1);
    EXPECT_EQ(errno, EAGAIN);
  }
  void expectDisable() {
    for (const auto& m : motors) expectPacket(CanPacketEncoder::create_disable_command(m));
    expectSilent();
  }
  void expectMit(size_t i, const MITParam& cmd) {
    expectPacket(CanPacketEncoder::create_mit_control_command(motors[i], cmd));
  }
  std::future<bool> startActivation() {
    auto result = std::async(std::launch::async, [this] { return bus->activate(); });
    for (const auto& m : motors) expectPacket(CanPacketEncoder::create_enable_command(m));
    return result;
  }
  void expectHold(size_t i, uint16_t angle_code) {
    const auto& axis = bus->axes[i];
    const double measured = (angle_code / 65535.0 * 25.0 - 12.5) / axis.motor_per_joint;
    EXPECT_DOUBLE_EQ(axis.measured.position, measured);
    EXPECT_DOUBLE_EQ(axis.command.q, measured);
    expectMit(i, {axis.kp, axis.kd, measured * axis.motor_per_joint, 0.0, 0.0});
  }
  void enterActive() {
    auto activation = startActivation();
    replyAll();
    ASSERT_TRUE(activation.get());
    now = Clock::now();
  }

  int fd[2]{-1, -1};
  bool fd_mode{};
  std::vector<Motor> motors;
  openarm::canbus::BusStatus stats;
  std::optional<MotorBus> bus;
  Clock::time_point now{};
};

TEST_F(MotorFeedbackBus, ActivationSeedsStateAndFirstHoldFromEveryAxis) {
  configure(TimeoutAction::Stop, 8);
  inject(feedback(7, 0));
  ASSERT_TRUE(bus->read(now));
  bus->write();
  expectSilent();
  for (auto& axis : bus->axes) axis.command = {1, 0.5, 0.2, 0.3, 2.0};
  // A backlog larger than one cycle's receive budget must be gone before enable.
  for (int i = 0; i < 70; ++i) inject(feedback(7, 1, 0x2222));
  auto activation = startActivation();
  for (size_t i = 0; i < 7; ++i) inject(feedback(i));
  auto short_frame = feedback(7);
  short_frame.len = 4;
  inject(short_frame);
  EXPECT_EQ(activation.wait_for(5ms), std::future_status::timeout);
  expectSilent();
  inject(feedback(7));
  ASSERT_TRUE(activation.get());
  expectSilent();
  for (int cycle = 0; cycle < 2; ++cycle) {
    bus->write();
    for (size_t i = 0; i < 8; ++i) expectHold(i, startAngleCode(i));
  }
  EXPECT_EQ(bus->axes[7].malformed_frames, 1u);
}

TEST_F(MotorFeedbackBus, ReleaseAndReactivationHoldLatestMeasurement) {
  configure(TimeoutAction::Stop, 8);
  enterActive();
  const MITParam moving{11, 1.2, 0.02, 0.3, -2.0};
  for (size_t i = 0; i < 8; ++i) {
    bus->axes[i].command = moving;
    inject(feedback(i, 1, 0x6000));
  }
  ASSERT_TRUE(bus->read(now));
  bus->release({"other_joint/effort", "joint3/velocity", "joint8/kp"});
  bus->write();
  for (size_t i = 0; i < 8; ++i) {
    if (i == 2 || i == 7) expectHold(i, 0x6000);
    else expectMit(i, moving);
  }
  ASSERT_TRUE(bus->deactivate());
  expectDisable();
  inject(feedback(2, 0));
  ASSERT_TRUE(bus->read(now + 200ms));
  bus->write();
  expectSilent();

  auto activation = startActivation();
  for (size_t i = 0; i < 8; ++i) inject(feedback(i, 1, 0x9300 + i));
  ASSERT_TRUE(activation.get());
  bus->write();
  for (size_t i = 0; i < 8; ++i) expectHold(i, 0x9300 + i);
}

TEST_F(MotorFeedbackBus, ActivationDeadlineDisablesSideAndNamesAllMissingAxes) {
  configure(TimeoutAction::Warn, 3);
  const auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  inject(feedback(1));  // An old reply for an axis that will stay silent.
  const auto start = Clock::now();
  auto activation = startActivation();
  inject(feedback(0));
  EXPECT_EQ(activation.wait_for(180ms), std::future_status::timeout);
  inject(feedback(0));  // Traffic late in the window must not restart the timeout.
  auto malformed = feedback(2);
  malformed.len = 4;
  inject(malformed);
  EXPECT_FALSE(activation.get());
  const auto elapsed = Clock::now() - start;
  EXPECT_GE(elapsed, 275ms);
  EXPECT_LT(elapsed, 450ms);  // Includes thread scheduling on the test host.
  expectDisable();
  EXPECT_EQ(messages, (std::vector<std::string>{"Activation failed, missing feedback from joint2, joint3"}));
  inject(feedback(1, 0));
  ASSERT_TRUE(bus->read(Clock::now()));
  bus->write();
  expectSilent();
}

TEST_F(MotorFeedbackBus, StopOnFaultDuringActivation) {
  configure(TimeoutAction::Stop);
  auto activation = startActivation();
  inject(feedback(0));
  inject(feedback(1, 0xa));
  EXPECT_FALSE(activation.get());
  expectDisable();
}

TEST_F(MotorFeedbackBus, MalformedFramesCannotRefreshOrReenable) {
  configure(TimeoutAction::Stop, 2, false);
  enterActive();
  now += 100ms;
  inject(feedback(0, 0));
  inject(feedback(1));
  ASSERT_TRUE(bus->read(now));
  expectPacket(CanPacketEncoder::create_enable_command(motors[0]));
  const auto previous = bus->axes[0].valid_samples;
  auto short_frame = feedback(0, 0);
  short_frame.len = 4;
  inject(short_frame);
  auto remote = feedback(0, 0);
  remote.can_id |= CAN_RTR_FLAG;
  inject(remote);
  auto wrong_axis = feedback(0, 0);
  wrong_axis.data[0] = 2;
  inject(wrong_axis);
  inject(feedback(1));
  EXPECT_FALSE(bus->read(now + 101ms));
  EXPECT_EQ(bus->axes[0].valid_samples, previous);
  EXPECT_EQ(bus->axes[0].last_sample, now);
  EXPECT_EQ(bus->axes[0].malformed_frames, 3u);
  expectDisable();  // No enable before either disable.
}

TEST_F(MotorFeedbackBus, ReenableNeedsFreshDisabledFrameAfterCooldown) {
  configure(TimeoutAction::Warn, 1);
  enterActive();
  now += 100ms;
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read(now));
  expectPacket(CanPacketEncoder::create_enable_command(motors[0]));
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read(now + 99ms));
  ASSERT_TRUE(bus->read(now + 100ms));
  expectSilent();
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read(now + 101ms));
  expectPacket(CanPacketEncoder::create_enable_command(motors[0]));
}

TEST_F(MotorFeedbackBus, StopOnFaultEvenWhenEnabledReplyIsAlreadyQueued) {
  configure(TimeoutAction::Stop);
  enterActive();
  inject(feedback(1, 0xa));
  inject(feedback(1, 1));
  EXPECT_FALSE(bus->read(now));
  expectDisable();
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read(now + 100ms));
  bus->write();
  expectSilent();
}

TEST_F(MotorFeedbackBus, WarnLogsFaultTimeoutAndRecoveryOnce) {
  configure(TimeoutAction::Warn, 1);
  enterActive();
  const auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  for (int i = 0; i < 5; ++i) {
    inject(feedback(0, 0xa));
    ASSERT_TRUE(bus->read(now));
  }
  ASSERT_TRUE(bus->read(now + 21ms));
  ASSERT_TRUE(bus->read(now + 2s));
  for (int i = 0; i < 2; ++i) {
    inject(feedback(0, 1));
    ASSERT_TRUE(bus->read(now + 2s));
  }
  ASSERT_TRUE(bus->read(now + 2021ms));
  EXPECT_EQ(messages, (std::vector<std::string>{"joint1 motor status 0xA",
      "joint1 feedback timeout (21.0 ms, outage 1)", "joint1 feedback recovered", "joint1 enabled",
      "joint1 feedback timeout (21.0 ms, outage 2)"}));
  expectSilent();
}

class GripperFeedback : public MotorFeedbackBus, public testing::WithParamInterface<double> {};

TEST_P(GripperFeedback, JointCoordinatesAndWireEncodingMatchSdk) {
  const double ratio = GetParam();
  configure(TimeoutAction::Warn, 8, false, ratio);
  enterActive();
  const auto& finger = bus->axes.back();
  const auto sample = feedback(7);
  const auto state = CanPacketDecoder::parse_motor_state_data(motors[7], {sample.data, sample.data + 8});
  EXPECT_DOUBLE_EQ(finger.measured.position, state.position / ratio);
  EXPECT_DOUBLE_EQ(finger.measured.velocity, state.velocity / ratio);
  EXPECT_DOUBLE_EQ(finger.measured.effort, state.torque * ratio);
  for (auto cmd : {MITParam{4, 0.2, 0.013, -1.2, 3.4}, MITParam{520, 6, 13, 60, 80},
                   MITParam{-1, -1, -13, -60, -80}}) {
    for (auto& axis : bus->axes) axis.command = cmd;
    bus->write();
    for (size_t i = 0; i < 7; ++i) expectMit(i, cmd);
    expectMit(7, {cmd.kp, cmd.kd, cmd.q * ratio, 0, cmd.tau / ratio});
  }
}

INSTANTIATE_TEST_SUITE_P(ParallelAndPinch, GripperFeedback,
                         testing::Values(PARALLEL_MOTOR_RAD_PER_M, 1.0));

TEST_F(MotorFeedbackBus, DisableAttemptsEveryAxisWhenSocketRejectsFrames) {
  configure(TimeoutAction::Stop);
  enterActive();
  close(fd[1]);
  fd[1] = -1;
  EXPECT_FALSE(bus->deactivate());
  EXPECT_EQ(stats.write_other.count, motors.size());
}

TEST_F(MotorFeedbackBus, NoHeapAllocationInSteadyStateReadWrite) {
  configure(TimeoutAction::Stop, 8);
  enterActive();
  size_t allocations = 0;
  for (int i = 0; i < 1000; ++i) {
    replyAll();
    now += 1ms;
    allocation_count = &allocations;
    const bool ok = bus->read(now);
    bus->write();
    allocation_count = nullptr;
    ASSERT_TRUE(ok);
    for (size_t axis = 0; axis < motors.size(); ++axis) expectHold(axis, startAngleCode(axis));
  }
  EXPECT_EQ(allocations, 0u);
}
}  // namespace
}  // namespace openarm_hardware
