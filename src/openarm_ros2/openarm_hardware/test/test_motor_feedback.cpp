// SPDX-License-Identifier: Apache-2.0

#include <poll.h>
#include <linux/can/error.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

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
std::vector<int> levels;
rcutils_logging_output_handler_t captureMessages() {
  EXPECT_EQ(rcutils_logging_initialize(), RCUTILS_RET_OK);
  messages.clear();
  levels.clear();
  const auto previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler([](const rcutils_log_location_t*, int severity, const char*,
                                        rcutils_time_point_value_t, const char* fmt, va_list* args) {
    char text[256];
    std::vsnprintf(text, sizeof(text), fmt, *args);
    messages.emplace_back(text);
    levels.push_back(severity);
  });
  return previous;
}

class MotorFeedbackBus : public testing::Test {
 protected:
  void SetUp() override { ASSERT_EQ(socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, fd), 0); }
  void TearDown() override {
    bus.reset();
    close(fd[0]);
    close(fd[1]);
  }
  void configure(TimeoutAction action, size_t count = 2, bool can_fd = true,
                 double hand_ratio = PARALLEL_MOTOR_RAD_PER_M,
                 int warning_cycles = DEFAULT_MISSING_WARNING_CYCLES) {
    fd_mode = can_fd;
    bus.emplace(fd[0], can_fd, stats, 20ms, action, warning_cycles);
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
  void expectHold(size_t i, uint16_t angle_code) {
    const auto& axis = bus->axes[i];
    const double measured = (angle_code / 65535.0 * 25.0 - 12.5) / axis.motor_per_joint;
    EXPECT_DOUBLE_EQ(axis.measured.position, measured);
    EXPECT_DOUBLE_EQ(axis.command.q, measured);
    expectMit(i, {axis.kp, axis.kd, measured * axis.motor_per_joint, 0.0, 0.0});
  }
  void enterActive() {
    for (size_t i = 0; i < motors.size(); ++i) inject(feedback(i, 0));
    ASSERT_TRUE(bus->activate());
    for (const auto& m : motors) expectPacket(CanPacketEncoder::create_enable_command(m));
  }
  void fillTx() {
    canfd_frame frame{};
    while (::send(fd[0], &frame, sizeof(frame), MSG_DONTWAIT) > 0) {}
    ASSERT_EQ(errno, EAGAIN);
  }
  void drainTx() {
    canfd_frame frame{};
    while (recv(fd[1], &frame, sizeof(frame), MSG_DONTWAIT) > 0) {}
  }

  int fd[2]{-1, -1};
  bool fd_mode{};
  std::vector<Motor> motors;
  openarm::canbus::BusStatus stats;
  std::optional<MotorBus> bus;
};

TEST_F(MotorFeedbackBus, InactiveRefreshAndImmediateActivationUseAllFreshSamples) {
  configure(TimeoutAction::Stop, 8);
  ASSERT_TRUE(bus->read());
  for (const auto& m : motors) expectPacket(CanPacketEncoder::create_refresh_command(m));
  for (size_t i = 0; i < 8; ++i) inject(feedback(i, 0));
  ASSERT_TRUE(bus->activate());
  for (const auto& m : motors) expectPacket(CanPacketEncoder::create_enable_command(m));
  replyAll();
  ASSERT_TRUE(bus->read());
  ASSERT_TRUE(bus->write());
  for (size_t i = 0; i < 8; ++i) expectHold(i, startAngleCode(i));
}

TEST_F(MotorFeedbackBus, ActivationRejectsStaleAndMalformedSamplesAndNamesMissingAxes) {
  configure(TimeoutAction::Stop, 3);
  inject(feedback(1));
  std::this_thread::sleep_for(25ms);  // This frame has been sitting in the kernel queue.
  inject(feedback(0, 0));
  auto short_frame = feedback(2);
  short_frame.len = 4;
  inject(short_frame);
  auto unknown = feedback(0);
  unknown.can_id = 0x53;
  inject(unknown);
  auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  auto start = Clock::now();
  EXPECT_FALSE(bus->activate());
  EXPECT_LT(Clock::now() - start, 50ms);
  EXPECT_TRUE(messages.empty());
  bus->log_diagnostics();
  ASSERT_GE(messages.size(), 2u);
  EXPECT_NE(messages.front().find("joint2, joint3"), std::string::npos);
  EXPECT_NE(messages.front().find("unmatched 1, last ID 0x53"), std::string::npos);
  expectSilent();
  bus->log_diagnostics();
  EXPECT_NE(messages.back().find("last CAN ID 0x53"), std::string::npos);
}

TEST_F(MotorFeedbackBus, DisabledDrivesPollAndNeverReplayAnEnableWhenMissingAxisReconnects) {
  using State = openarm_control_msgs::msg::DriveState;
  configure(TimeoutAction::Stop);
  inject(feedback(0, 1));  // Powered before the process started.
  ASSERT_TRUE(bus->read());
  expectPacket(CanPacketEncoder::create_disable_command(motors[0]));
  for (const auto& m : motors) expectPacket(CanPacketEncoder::create_refresh_command(m));
  inject(feedback(0, 0));
  ASSERT_FALSE(bus->activate());
  EXPECT_EQ(bus->feedback().missing, 2);
  inject(feedback(1, 0));
  ASSERT_TRUE(bus->read());
  EXPECT_EQ(bus->feedback().state, State::DISABLED);
  ASSERT_TRUE(bus->write());
  expectSilent();
  bus->release({"joint1/position"}, {});
  EXPECT_FALSE(bus->activate());  // Old references must be released before rearming.
  bus->release({}, {"joint1/position"});
  ASSERT_TRUE(bus->activate());
  EXPECT_EQ(bus->feedback().state, State::ENABLING);
  for (const auto& m : motors) expectPacket(CanPacketEncoder::create_enable_command(m));
  replyAll();
  ASSERT_TRUE(bus->read());
  EXPECT_EQ(bus->feedback().state, State::ENABLED);
  EXPECT_TRUE(bus->activate());  // Repeating enable leaves the current session intact.
  expectSilent();
}

TEST_F(MotorFeedbackBus, StaleQueueCannotRefreshRunningWatchdog) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  replyAll();
  std::this_thread::sleep_for(25ms);
  EXPECT_TRUE(bus->read());
  EXPECT_EQ(bus->axes[0].valid_samples, 1u);
  expectDisable();
}

TEST_F(MotorFeedbackBus, EnabledConfirmationHasABoundedDeadlineDespiteFreshDisabledReports) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  // Pass the startup deadline, then provide a fresh DISABLED response.
  std::this_thread::sleep_for(310ms);
  inject(feedback(0, 0));
  EXPECT_TRUE(bus->read());
  drainTx();
  EXPECT_TRUE(bus->disabling());
  EXPECT_TRUE(bus->write());
  expectSilent();
}

TEST_F(MotorFeedbackBus, EnabledReplyAfterDeadlineCannotRetroactivelyConfirmActivation) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  std::this_thread::sleep_for(310ms);
  replyAll();
  EXPECT_TRUE(bus->read());
  expectDisable();
}

TEST_F(MotorFeedbackBus, EnableRetriesOnlyDuringExplicitRequest) {
  configure(TimeoutAction::Warn, 1);
  enterActive();
  std::this_thread::sleep_for(105ms);
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read());
  expectPacket(CanPacketEncoder::create_enable_command(motors[0]));
  inject(feedback(0, 0));
  ASSERT_TRUE(bus->read());
  expectSilent();
  replyAll();
  ASSERT_TRUE(bus->read());
  inject(feedback(0, 0));  // A motor reset after it confirmed ENABLED.
  ASSERT_TRUE(bus->read());
  expectDisable();
}

TEST_F(MotorFeedbackBus, ReleaseResetsOnlyUnclaimedInterfacesDuringGravityHandoff) {
  configure(TimeoutAction::Stop, 2);
  enterActive();
  const MITParam gravity{0, 0.275, 0.2, 0, 1.5};
  for (auto& axis : bus->axes) axis.command = gravity;
  const std::vector<std::string> reclaimed{"joint1/position", "joint1/velocity", "joint1/kp",
                                           "joint1/kd", "joint1/effort"};
  auto stopped = reclaimed;
  stopped.insert(stopped.end(), {"joint2/position", "mit/joint1/position"});
  bus->release(reclaimed, stopped);
  ASSERT_TRUE(bus->write());
  expectMit(0, gravity);
  expectMit(1, {0, 0.275, bus->axes[1].measured.position, 0, 1.5});
  bus->release({}, reclaimed);
  ASSERT_TRUE(bus->write());
  expectHold(0, startAngleCode(0));
  expectMit(1, {0, 0.275, bus->axes[1].measured.position, 0, 1.5});
}

TEST_F(MotorFeedbackBus, StopOnFaultDuringActivationEvenWithEnabledReplyQueued) {
  configure(TimeoutAction::Stop, 1);
  inject(feedback(0, 0xa));
  replyAll();
  EXPECT_FALSE(bus->activate());
  expectDisable();
}

TEST_F(MotorFeedbackBus, FreshFaultedAxisCannotBeEnabledUnderWarn) {
  configure(TimeoutAction::Warn, 1);
  inject(feedback(0, 0xa));
  ASSERT_TRUE(bus->read());
  expectPacket(CanPacketEncoder::create_refresh_command(motors[0]));
  EXPECT_FALSE(bus->activate());
  expectDisable();
}

TEST_F(MotorFeedbackBus, StopOnFaultEvenWhenEnabledReplyIsAlreadyQueued) {
  configure(TimeoutAction::Stop);
  enterActive();
  inject(feedback(1, 0xa));
  inject(feedback(1, 1));
  EXPECT_FALSE(bus->read());
  expectDisable();
}

TEST_F(MotorFeedbackBus, MalformedRepliesCannotRefreshState) {
  configure(TimeoutAction::Stop, 1, false);
  enterActive();
  auto frame = feedback(0, 0);
  frame.len = 4;
  inject(frame);
  frame = feedback(0, 0);
  frame.can_id |= CAN_RTR_FLAG;
  inject(frame);
  frame = feedback(0, 0);
  frame.data[0] = 2;
  inject(frame);
  ASSERT_TRUE(bus->read());
  EXPECT_EQ(bus->axes[0].valid_samples, 1u);
  EXPECT_EQ(bus->axes[0].malformed_frames, 3u);
  expectSilent();
}

TEST_F(MotorFeedbackBus, WarnSubmitsOnlyTransitionsWithoutLoggingOrAllocatingInRead) {
  configure(TimeoutAction::Warn, 1);
  enterActive();
  auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  size_t allocations = 0;
  for (int i = 0; i < 5; ++i) {
    inject(feedback(0, 0xa));
    allocation_count = &allocations;
    const auto ok = bus->read();
    allocation_count = nullptr;
    ASSERT_TRUE(ok);
  }
  EXPECT_EQ(allocations, 0u);
  std::this_thread::sleep_for(25ms);
  EXPECT_TRUE(bus->read());
  EXPECT_TRUE(bus->read());
  replyAll();
  EXPECT_TRUE(bus->read());
  EXPECT_TRUE(messages.empty());
  bus->log_diagnostics();
  EXPECT_EQ(messages.size(), 4u);  // Fault, timeout, enabled and recovery.
}

TEST_F(MotorFeedbackBus, MissingMotorsWarnEveryHundredControlReadsUntilEachRecovers) {
  configure(TimeoutAction::Stop);
  auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  std::this_thread::sleep_for(25ms);
  for (int i = 0; i < 100; ++i) ASSERT_TRUE(bus->read(false));
  for (int cycle = 1; cycle <= 300; ++cycle) {
    if (cycle > 100) inject(feedback(0, 0));
    if (cycle > 200) inject(feedback(1, 0));
    ASSERT_TRUE(bus->read());
    bus->log_diagnostics();
    const size_t expected = cycle == 100 ? 2 : cycle == 200 ? 1 : 0;
    ASSERT_EQ(messages.size(), expected) << cycle;
    for (size_t i = 0; i < expected; ++i) {
      EXPECT_EQ(levels[i], RCUTILS_LOG_SEVERITY_WARN);
      EXPECT_NE(messages[i].find(cycle == 200 || i == 1 ? "joint2" : "joint1"), std::string::npos);
    }
    messages.clear();
    levels.clear();
  }
}

TEST_F(MotorFeedbackBus, RunningTimeoutRepeatsThroughDisableAndSkipsConfirmedAxis) {
  configure(TimeoutAction::Warn, 2, true, PARALLEL_MOTOR_RAD_PER_M, 3);
  enterActive();
  replyAll();
  ASSERT_TRUE(bus->read());
  bus->log_diagnostics();
  std::this_thread::sleep_for(25ms);
  auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  for (int tick = 0; tick <= 9; ++tick) {
    if (tick == 4) {
      bus->request_disable();
      inject(feedback(0, 0));
      bus->service_disable();
      ASSERT_TRUE(bus->disabling());
    }
    if (tick < 4) inject(feedback(0));
    ASSERT_TRUE(bus->read());
    bus->log_diagnostics();
    ASSERT_EQ(messages.size(), tick % 3 == 0 ? 1u : 0u) << tick;
    if (!messages.empty()) {
      EXPECT_NE(messages[0].find("joint2: feedback timeout"), std::string::npos);
    }
    messages.clear();
  }
}

TEST(MotorFeedback, MissingPortReportsErrorsImmediatelyAndEveryHundredReads) {
  using State = openarm_control_msgs::msg::DriveState;
  openarm::canbus::BusStatus stats;
  MotorBus bus("oa_test_absent", true, stats, 20ms, TimeoutAction::Stop, 100, rclcpp::get_logger("OpenArmHW.left"));
  bus.axes.emplace_back(Motor(MotorType::DM8009, 1, 0x11), "joint1", 1.0, 30.0, 0.3);
  auto previous = captureMessages();
  RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
  ASSERT_TRUE(bus.read(false));
  for (int cycle = 0; cycle <= 200; ++cycle) {
    if (cycle) {
      ASSERT_TRUE(bus.read());
    }
    ASSERT_FALSE(bus.activate());
    bus.request_disable();
    ASSERT_TRUE(bus.write());
    ASSERT_EQ(bus.feedback().state, State::UNCONFIRMED);
    ASSERT_EQ(bus.feedback().missing, 1);
    bus.log_diagnostics();
    ASSERT_EQ(messages.size(), cycle % 100 == 0 ? 1u : 0u) << cycle;
    if (!messages.empty()) {
      EXPECT_EQ(levels.back(), RCUTILS_LOG_SEVERITY_ERROR);
      EXPECT_NE(messages.back().find("CAN port oa_test_absent offline"), std::string::npos);
    }
    messages.clear();
  }
}

TEST_F(MotorFeedbackBus, BusOffAndRxSystemErrorStopImmediately) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  can_frame frame{};
  frame.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  frame.len = CAN_ERR_DLC;
  ASSERT_EQ(send(fd[1], &frame, CAN_MTU, 0), CAN_MTU);
  EXPECT_FALSE(bus->read());
  EXPECT_EQ(stats.bus_off.count, 1u);
  expectDisable();
}

TEST_F(MotorFeedbackBus, BusOffDuringDisableReachesManagerEvenWhenAllAxesConfirm) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  bus->deactivate();
  expectDisable();
  can_frame busoff{};
  busoff.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  busoff.len = CAN_ERR_DLC;
  ASSERT_EQ(send(fd[1], &busoff, CAN_MTU, 0), CAN_MTU);
  inject(feedback(0, 0));
  bus->service_disable();
  bus->service_disable();
  ASSERT_FALSE(bus->disabling());
  ASSERT_TRUE(bus->axes[0].disabled_confirmed);
  EXPECT_FALSE(bus->read());
}

TEST_F(MotorFeedbackBus, EmptyReceiveIsHealthyButBadDescriptorIsFault) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  EXPECT_TRUE(bus->read());
  close(fd[0]); fd[0] = -1;
  EXPECT_FALSE(bus->read());
  EXPECT_TRUE(bus->disabling());
}

TEST_F(MotorFeedbackBus, BackpressureRecoversOrRevokesAndRetriesAcrossErrorCallback) {
  configure(TimeoutAction::Stop, 2);
  enterActive();
  fillTx();
  EXPECT_TRUE(bus->write());
  drainTx();
  EXPECT_TRUE(bus->write());
  drainTx();
  fillTx();
  ASSERT_TRUE(bus->write());
  std::this_thread::sleep_for(22ms);
  EXPECT_FALSE(bus->write());
  bus->deactivate();  // on_error follows the failed write.
  ASSERT_TRUE(bus->disabling());
  for (auto& axis : bus->axes) { EXPECT_EQ(axis.disable_attempts, 1u); EXPECT_EQ(axis.disable_errno, EAGAIN); }
  drainTx();
  inject(feedback(0, 0)); // Predates the first successful disable.
  std::this_thread::sleep_for(12ms);
  bus->service_disable();
  expectDisable();
  inject(feedback(1, 0));
  std::this_thread::sleep_for(12ms);
  bus->service_disable();
  expectPacket(CanPacketEncoder::create_disable_command(motors[0]));
  expectSilent();
  inject(feedback(0, 0));
  bus->service_disable();
  EXPECT_FALSE(bus->disabling());
  for (auto& axis : bus->axes) EXPECT_TRUE(axis.disabled_confirmed);
}

TEST_F(MotorFeedbackBus, WorkerCompletesDisableWhenManagerStopsCallingReadAndWrite) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  bus->start_worker();
  fillTx();
  bus->axes[0].command.kd = std::numeric_limits<double>::infinity();
  ASSERT_FALSE(bus->write());
  bus->deactivate();  // on_error, with no more manager cycles after it.
  drainTx();
  expectPacket(CanPacketEncoder::create_disable_command(motors[0]));
  inject(feedback(0, 0));
  const auto deadline = Clock::now() + 500ms;
  while (bus->disabling() && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
  ASSERT_FALSE(bus->disabling());
  EXPECT_TRUE(bus->axes[0].disabled_confirmed);
  EXPECT_GE(bus->axes[0].disable_attempts, 2u);
  EXPECT_GE(bus->axes[0].disable_failures, 1u);
  inject(feedback(0, 0, 0x6589));
  ASSERT_TRUE(bus->activate());
  expectPacket(CanPacketEncoder::create_enable_command(motors[0]));
  ASSERT_TRUE(bus->write());
  expectHold(0, 0x6589);
}

TEST_F(MotorFeedbackBus, UnconfirmedDisableStopsRetryingAtDeadlineAndBlocksReactivation) {
  configure(TimeoutAction::Stop, 1);
  enterActive();
  bus->deactivate();
  expectDisable();
  std::this_thread::sleep_for(310ms);
  bus->service_disable();
  EXPECT_FALSE(bus->disabling());
  expectSilent();
  EXPECT_TRUE(bus->read());  // Offline motors keep the manager and polling alive.
  expectPacket(CanPacketEncoder::create_refresh_command(motors[0]));
  bus->deactivate();  // The error transition must not restart the expired retry window.
  expectSilent();
  replyAll();
  EXPECT_FALSE(bus->activate());
  expectDisable();
}

class NonfiniteCommand : public MotorFeedbackBus, public testing::WithParamInterface<double MITParam::*> {};

TEST_P(NonfiniteCommand, NoSaturatedFrameEvenInWarnMode) {
  configure(TimeoutAction::Warn, 1);
  enterActive();
  bus->axes[0].command.*GetParam() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(bus->write());
  expectDisable();  // First and only frame: no saturated MIT command.
}

INSTANTIATE_TEST_SUITE_P(MitFields, NonfiniteCommand,
    testing::Values(&MITParam::q, &MITParam::dq, &MITParam::tau, &MITParam::kp, &MITParam::kd));

TEST(MotorFeedback, InvalidHardwareParametersFailBeforeOpeningSocket) {
  for (auto entry : {std::pair{"kp1", "10x"}, {"kp_hand", "inf"}, {"kd3", "nan"},
                     {"kp2", "501"}, {"kd_hand", "5.1"}, {"kd1", "-1"},
                     {"missing_motor_warning_cycles", "0"}, {"can_interface", ""}}) {
    hardware_interface::HardwareInfo info;
    info.type = "system";
    info.hardware_parameters[entry.first] = entry.second;
    auto previous = captureMessages();
    RCPPUTILS_SCOPE_EXIT(rcutils_logging_set_output_handler(previous));
    OpenArmHW hardware;
    EXPECT_EQ(hardware.on_init(info), hardware_interface::CallbackReturn::ERROR);
    ASSERT_FALSE(messages.empty());
    EXPECT_NE(messages.back().find(entry.first), std::string::npos);
  }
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

TEST_F(MotorFeedbackBus, NoHeapAllocationInSteadyStateReadWrite) {
  configure(TimeoutAction::Stop, 8);
  enterActive();
  size_t allocations = 0;
  for (int i = 0; i < 1000; ++i) {
    replyAll();
    allocation_count = &allocations;
    const bool ok = bus->read();
    bus->write();
    allocation_count = nullptr;
    ASSERT_TRUE(ok);
    for (size_t axis = 0; axis < motors.size(); ++axis) expectHold(axis, startAngleCode(axis));
  }
  EXPECT_EQ(allocations, 0u);
}
}  // namespace
}  // namespace openarm_hardware
