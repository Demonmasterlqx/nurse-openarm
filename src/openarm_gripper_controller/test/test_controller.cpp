// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <limits>
#include <memory>
#include <new>
#include <vector>

#include "control_msgs/action/gripper_command.hpp"
#include "controller_interface/controller_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_action/create_client.hpp"
#include "rcpputils/scope_exit.hpp"
#include "std_msgs/msg/float64.hpp"

namespace {
// The ROS middleware and RealtimePublisher have their own non-RT threads.
thread_local size_t* allocation_count = nullptr;

void CountAllocation() {
  if (allocation_count) ++*allocation_count;
}

template <class Function>
size_t AllocationsDuring(Function run) {
  size_t count = 0;
  allocation_count = &count;
  RCPPUTILS_SCOPE_EXIT(allocation_count = nullptr);
  run();
  return count;
}
}  // namespace

// Count plugin and library allocations on the calling thread, including C++
// new.
extern "C" void* __libc_malloc(size_t) noexcept;
extern "C" void* __libc_calloc(size_t, size_t) noexcept;
extern "C" void* __libc_realloc(void*, size_t) noexcept;
extern "C" void* malloc(size_t size) noexcept {
  CountAllocation();
  return __libc_malloc(size);
}
extern "C" void* calloc(size_t n, size_t size) noexcept {
  CountAllocation();
  return __libc_calloc(n, size);
}
extern "C" void* realloc(void* ptr, size_t size) noexcept {
  CountAllocation();
  return __libc_realloc(ptr, size);
}

void* operator new(size_t size) {
  if (void* ptr = std::malloc(size ? size : 1)) return ptr;
  throw std::bad_alloc();
}
void* operator new[](size_t size) { return ::operator new(size); }
void* operator new(size_t size, std::align_val_t align) {
  void* ptr;
  if (posix_memalign(&ptr, static_cast<size_t>(align), size ? size : 1) != 0)
    throw std::bad_alloc();
  CountAllocation();
  return ptr;
}
void* operator new[](size_t size, std::align_val_t align) {
  return ::operator new(size, align);
}
void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete[](void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, size_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, size_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, size_t, std::align_val_t) noexcept {
  std::free(ptr);
}
void operator delete[](void* ptr, size_t, std::align_val_t) noexcept {
  std::free(ptr);
}

namespace {
using namespace std::chrono_literals;
using controller_interface::return_type;
using Controller = controller_interface::ControllerInterface;
using Action = control_msgs::action::GripperCommand;
using ClientGoal = rclcpp_action::ClientGoalHandle<Action>;
using State = lifecycle_msgs::msg::State;
using hardware_interface::CommandInterface;
using hardware_interface::StateInterface;

class Gripper : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    controller = loader.createSharedInstance(
        "openarm_gripper_controller/GripperController");
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "gripper";
    params.controller_manager_update_rate = params.update_rate = 1000;
    params.robot_description =
        R"(<robot name="test"><link name="base"/><link name="tip"/>
      <joint name="finger" type="prismatic"><parent link="base"/><child link="tip"/>
      <limit lower="0" upper="1" effort="1" velocity="2"/></joint></robot>)";
    params.node_options.parameter_overrides({{"joint", "finger"},
                                             {"max_velocity", 2.0},
                                             {"max_position_error", 0.1},
                                             {"goal_tolerance", 0.001},
                                             {"stall_velocity_threshold", 0.02},
                                             {"stall_timeout", 1.1}});
    ASSERT_EQ(controller->init(params), return_type::OK);
    ASSERT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
    std::vector<hardware_interface::LoanedCommandInterface> loaned;
    for (const auto* name : {"position", "kp", "kd", "effort"}) {
      commands.push_back(std::make_shared<CommandInterface>("finger", name));
      loaned.emplace_back(commands.back(), nullptr);
    }
    state = std::make_shared<StateInterface>("finger", "position");
    ASSERT_TRUE(state->set_value(0.25));
    std::vector<hardware_interface::LoanedStateInterface> states;
    states.emplace_back(state);
    controller->assign_interfaces(std::move(loaned), std::move(states));
    node = std::make_shared<rclcpp::Node>("gripper_test");
    client = rclcpp_action::create_client<Action>(node, "/gripper/gripper_cmd");
    reference =
        node->create_publisher<std_msgs::msg::Float64>("/gripper/reference", 1);
    executor.add_node(node);
    executor.add_node(controller->get_node()->get_node_base_interface());
    ASSERT_TRUE(client->wait_for_action_server(5s));
  }

  void Activate() {
    ASSERT_EQ(controller->get_node()->activate().id(),
              State::PRIMARY_STATE_ACTIVE);
  }
  ClientGoal::SharedPtr Send(double position, double effort = 0.0) {
    Action::Goal goal;
    goal.command.position = position;
    goal.command.max_effort = effort;
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.feedback_callback = [this](ClientGoal::SharedPtr,
                                       Action::Feedback::ConstSharedPtr msg) {
      feedback = msg->position;
    };
    auto sent = client->async_send_goal(goal, options);
    if (executor.spin_until_future_complete(sent, 3s) !=
        rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("goal response timeout");
    return sent.get();
  }
  ClientGoal::WrappedResult Result(const ClientGoal::SharedPtr& goal) {
    auto future = client->async_get_result(goal);
    if (executor.spin_until_future_complete(future, 3s) !=
        rclcpp::FutureReturnCode::SUCCESS)
      throw std::runtime_error("action result timeout");
    return future.get();
  }
  void CheckCycles(int count) {
    int successful = 0;
    const auto allocations = AllocationsDuring([&] {
      for (int i = 0; i < count; ++i) {
        time += period;
        if (controller->update(time, period) == return_type::OK) ++successful;
      }
    });
    ASSERT_EQ(successful, count);
    EXPECT_EQ(allocations, 0u);
  }
  void Publish(double position) {
    std_msgs::msg::Float64 msg;
    msg.data = position;
    reference->publish(msg);
    executor.spin_all(30ms);
  }
  pluginlib::ClassLoader<Controller> loader{
      "controller_interface", "controller_interface::ControllerInterface"};
  std::vector<CommandInterface::SharedPtr> commands;
  StateInterface::SharedPtr state;
  std::shared_ptr<Controller> controller;
  rclcpp::Node::SharedPtr node;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp_action::Client<Action>::SharedPtr client;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr reference;
  double feedback = -1.0;
  rclcpp::Time time{0, 0, RCL_ROS_TIME};
  const rclcpp::Duration period = rclcpp::Duration::from_nanoseconds(1'000'000);
};

TEST_F(Gripper, ActivateAndIdleUpdatesAllocateNothing) {
  const auto& lifecycle = controller->get_node()->get_current_state();
  controller_interface::CallbackReturn result;
  EXPECT_EQ(
      AllocationsDuring([&] { result = controller->on_activate(lifecycle); }),
      0u);
  ASSERT_EQ(result, controller_interface::CallbackReturn::SUCCESS);
  CheckCycles(1000);
  EXPECT_EQ(commands[0]->get_optional(), 0.25);
  EXPECT_EQ(commands[1]->get_optional(), 5.0);
  EXPECT_EQ(commands[2]->get_optional(), 0.1);
}

TEST_F(Gripper, ReachedGoalAndFeedbackAllocateNothingInUpdate) {
  Activate();
  auto goal = Send(0.8, 0.1);
  ASSERT_TRUE(goal);
  CheckCycles(1000);
  EXPECT_DOUBLE_EQ(*commands[0]->get_optional(), 0.27);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (feedback < 0.0 && std::chrono::steady_clock::now() < deadline)
    executor.spin_once(10ms);
  EXPECT_DOUBLE_EQ(feedback, 0.25);
  ASSERT_TRUE(state->set_value(0.8));
  CheckCycles(1);
  auto result = Result(goal);
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_TRUE(result.result->reached_goal);
  EXPECT_FALSE(result.result->stalled);
}

TEST_F(Gripper, QuantizedSlowMotionDoesNotStall) {
  Activate();
  auto goal = Send(1.0);
  ASSERT_TRUE(goal);
  for (int cycle = 0; cycle < 30; ++cycle) {
    ASSERT_TRUE(state->set_value(0.25 + cycle * 0.005));
    CheckCycles(100);
  }
  auto pending = client->async_get_result(goal);
  EXPECT_EQ(executor.spin_until_future_complete(pending, 30ms),
            rclcpp::FutureReturnCode::TIMEOUT);
}

TEST_F(Gripper, DetectsStallAfterTheMeasuredWindow) {
  Activate();
  auto goal = Send(1.0);
  ASSERT_TRUE(goal);
  CheckCycles(1000);
  ASSERT_TRUE(state->set_value(0.3));
  CheckCycles(1000);
  auto pending = client->async_get_result(goal);
  EXPECT_EQ(executor.spin_until_future_complete(pending, 30ms),
            rclcpp::FutureReturnCode::TIMEOUT);
  // One encoder count of jitter within the window still indicates a stall.
  ASSERT_TRUE(state->set_value(0.3001));
  CheckCycles(102);
  auto result = Result(goal);
  EXPECT_EQ(result.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_FALSE(result.result->reached_goal);
  EXPECT_TRUE(result.result->stalled);
  EXPECT_DOUBLE_EQ(result.result->position, 0.3001);
}

TEST_F(Gripper, NewActionPreemptsEvenBeforeUpdate) {
  Activate();
  auto first = Send(0.8);
  auto second = Send(0.25);
  ASSERT_TRUE(first && second);
  EXPECT_EQ(Result(first).code, rclcpp_action::ResultCode::ABORTED);
  CheckCycles(1);
  EXPECT_TRUE(Result(second).result->reached_goal);
}

TEST_F(Gripper, StreamAbortsActionAndActivationDiscardsOldReference) {
  Activate();
  auto goal = Send(1.0);
  ASSERT_TRUE(goal);
  Publish(0.0);
  EXPECT_EQ(Result(goal).code, rclcpp_action::ResultCode::ABORTED);
  CheckCycles(1);
  EXPECT_LT(*commands[0]->get_optional(), 0.25);
  ASSERT_EQ(controller->get_node()->deactivate().id(),
            State::PRIMARY_STATE_INACTIVE);
  Activate();
  CheckCycles(1);
  EXPECT_DOUBLE_EQ(*commands[0]->get_optional(), 0.25);
}

TEST_F(Gripper, RejectsInvalidInputsWithoutDisplacingActiveGoal) {
  EXPECT_FALSE(Send(0.25));
  Activate();
  auto goal = Send(0.25);
  ASSERT_TRUE(goal);
  EXPECT_FALSE(Send(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(Send(0.8, -1.0));
  Publish(std::numeric_limits<double>::quiet_NaN());
  CheckCycles(1);
  EXPECT_TRUE(Result(goal).result->reached_goal);
}

TEST_F(Gripper, CancelHoldsMeasuredPosition) {
  Activate();
  auto goal = Send(1.0);
  ASSERT_TRUE(goal);
  CheckCycles(20);
  auto canceled = client->async_cancel_goal(goal);
  ASSERT_EQ(executor.spin_until_future_complete(canceled, 2s),
            rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(Result(goal).code, rclcpp_action::ResultCode::CANCELED);
  CheckCycles(100);
  EXPECT_DOUBLE_EQ(*commands[0]->get_optional(), 0.25);
}
}  // namespace
