// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <array>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "controller/dynamics.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "openarm_control_msgs/srv/set_control_mode.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "feedforward.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcpputils/scope_exit.hpp"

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

// Eigen in the system KDL shared library calls malloc directly. Interpose the
// glibc entry points in this executable so those calls and C++ new count once.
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
void operator delete(void* ptr, size_t, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, size_t, std::align_val_t) noexcept { std::free(ptr); }

namespace {
constexpr int kCycles = 1000;
constexpr char kTip[] = "openarm_left_ee_base_link";
using Controller = controller_interface::ChainableControllerInterface;
using controller_interface::return_type;
using hardware_interface::CommandInterface;
using hardware_interface::StateInterface;
using State = lifecycle_msgs::msg::State;
using SetMode = openarm_control_msgs::srv::SetControlMode;
using namespace std::chrono_literals;

TEST(RealtimeAllocations, Dynamics) {
  Dynamics dynamics(TEST_URDF, "openarm_body_link0", {kTip});
  ASSERT_TRUE(dynamics.Init());
  std::array<double, 7> q{}, dq{}, gravity{}, coriolis{}, inertia{};
  const auto allocations = AllocationsDuring([&] {
    for (int i = 0; i < kCycles; ++i) {
      dynamics.GetGravity(q.data(), gravity.data());
      dynamics.GetCoriolis(q.data(), dq.data(), coriolis.data());
      dynamics.GetMassMatrixDiagonal(q.data(), inertia.data());
    }
  });
  EXPECT_EQ(allocations, 0u);
}

class ControllerAllocations : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  virtual std::string InitialMode() const { return "impedance"; }

  void SetUp() override {
    controller = loader.createSharedInstance("openarm_mit_controller/MitController");
    std::ifstream urdf(TEST_URDF);
    ASSERT_TRUE(urdf.is_open());
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "left_mit_controller";
    params.robot_description.assign(std::istreambuf_iterator<char>(urdf), {});
    params.controller_manager_update_rate = 1000;
    params.update_rate = 1000;
    std::vector<std::string> joints;
    for (int i = 1; i <= 7; ++i) {
      joints.push_back("openarm_left_joint" + std::to_string(i));
    }
    params.node_options.parameter_overrides({
        {"joints", joints}, {"tip_link", kTip}, {"initial_control_mode", InitialMode()},
        {"friction.breakaway", std::vector<double>(7, 0.6)}, {"coriolis_scale", 0.7},
        {"inertia_scale", 0.8}, {"gravity_scale", 0.2}, {"friction_scale", 0.4}});
    ASSERT_EQ(controller->init(params), return_type::OK);
    ASSERT_EQ(controller->configure().id(), State::PRIMARY_STATE_INACTIVE);
    references = controller->export_reference_interfaces();
    ASSERT_EQ(references.size(), 21u);

    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (const auto& joint : joints) {
      for (const auto* name : {"position", "velocity", "effort", "kp", "kd"}) {
        commands.push_back(std::make_shared<CommandInterface>(joint, name));
        loaned_commands.emplace_back(commands.back(), nullptr);
      }
      for (const auto* name : {"position", "velocity"}) {
        states.push_back(std::make_shared<StateInterface>(joint, name));
        ASSERT_TRUE(states.back()->set_value(0.125));
        loaned_states.emplace_back(states.back());
      }
    }
    controller->assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
  }

  void CheckUpdates(bool chained) {
    if (chained) ASSERT_TRUE(controller->set_chained_mode(true));
    ASSERT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
    if (chained) {
      for (const auto& reference : references) ASSERT_TRUE(reference->set_value(0.25));
    }
    // A displaced arm has a different gravity target even with a held subscriber reference.
    for (size_t i = 0; i < 7; ++i) ASSERT_TRUE(states[2 * i]->set_value(0.05));
    auto node = std::make_shared<rclcpp::Node>("mode_client");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(controller->get_node()->get_node_base_interface());
    auto client = node->create_client<SetMode>("/left_mit_controller/set_control_mode");
    ASSERT_TRUE(client->wait_for_service(3s));
    auto request_mode = [&](const char* mode, bool accepted) {
      auto request = std::make_shared<SetMode::Request>();
      request->mode = mode;
      auto future = client->async_send_request(request);
      ASSERT_EQ(executor.spin_until_future_complete(future, 3s), rclcpp::FutureReturnCode::SUCCESS);
      auto response = future.get();
      EXPECT_EQ(response->success, accepted) << response->message;
      EXPECT_FALSE(response->message.empty());
    };

    Dynamics dynamics(TEST_URDF, "openarm_body_link0", {kTip});
    ASSERT_TRUE(dynamics.Init());
    std::array<double, 7> q, v, gravity_torque, coriolis, inertia;
    q.fill(0.05);
    v.fill(0.125);
    dynamics.GetGravity(q.data(), gravity_torque.data());
    dynamics.GetCoriolis(q.data(), v.data(), coriolis.data());
    dynamics.GetMassMatrixDiagonal(q.data(), inertia.data());
    const auto& ctl = controller->get_node();
    const auto values = [&](const char* name) { return ctl->get_parameter(name).as_double_array(); };
    const auto fc = values("friction.fc"), k = values("friction.k");
    const auto fv = values("friction.fv"), fo = values("friction.fo");
    const auto cap = values("max_feedforward_effort"), kp = values("stiffness");
    const auto kd = values("damping"), drag = values("gravity_mode.damping");
    const double position_ref = chained ? 0.25 : 0.125;
    const double derivative = chained ? 0.25 : 0.0;
    auto check = [&](bool gravity, double static_scale) {
      CheckCycles(1);  // Includes the mode change and adoption of online gains.
      for (size_t i = 0; i < 7; ++i) {
        double effort = 0.2 * gravity_torque[i] +
            0.4 * openarm_mit_controller::Friction(v[i], fc[i], k[i], fv[i], fo[i]);
        if (!gravity) {
          effort += 0.7 * coriolis[i] + 0.8 * inertia[i] * derivative +
                    static_scale * 0.6 * std::tanh((position_ref - q[i]) / 0.005);
        }
        EXPECT_EQ(commands[i * 5]->get_optional(), gravity ? q[i] : position_ref);
        EXPECT_EQ(commands[i * 5 + 1]->get_optional(), gravity ? 0.0 : derivative);
        EXPECT_NEAR(commands[i * 5 + 2]->get_optional().value(),
                    std::clamp(effort, -cap[i], cap[i]), 1e-10);
        EXPECT_EQ(commands[i * 5 + 3]->get_optional(), gravity ? 0.0 : kp[i]);
        EXPECT_EQ(commands[i * 5 + 4]->get_optional(), gravity ? drag[i] : kd[i]);
        EXPECT_EQ(references[i * 3]->get_optional(), position_ref);
      }
      CheckCycles(kCycles);
    };
    check(false, 1.0);
    request_mode("gravity", true);
    EXPECT_EQ(commands[3]->get_optional(), kp[0]);
    check(true, 1.0);
    request_mode("unknown", false);
    check(true, 1.0);
    request_mode("impedance", true);
    ASSERT_TRUE(ctl->set_parameter({"friction_static_scale", 0.5}).successful);
    check(false, 0.5);
    EXPECT_EQ(controller->get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    controller->release_interfaces();
    EXPECT_EQ(controller->get_node()->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  }

  void CheckCycles(int count) {
    int successful = 0;
    const auto allocations = AllocationsDuring([&] {
      for (int i = 0; i < count; ++i) {
        time += period;
        if (controller->update(time, period) == return_type::OK) ++successful;
      }
    });
    EXPECT_EQ(allocations, 0u);
    EXPECT_EQ(successful, count);
  }
  rclcpp::Time time{0, 0, RCL_ROS_TIME};
  const rclcpp::Duration period = rclcpp::Duration::from_nanoseconds(1'000'000);
  pluginlib::ClassLoader<Controller> loader{"controller_interface",
                                            "controller_interface::ChainableControllerInterface"};
  std::vector<CommandInterface::SharedPtr> commands, references;
  std::vector<StateInterface::SharedPtr> states;
  std::shared_ptr<Controller> controller;
};

TEST_F(ControllerAllocations, SubscriberUpdates) { CheckUpdates(false); }
TEST_F(ControllerAllocations, ChainedUpdates) { CheckUpdates(true); }
TEST_F(ControllerAllocations, ActivateCallback) {
  const auto& state = controller->get_node()->get_current_state();
  controller_interface::CallbackReturn result;
  const auto allocations = AllocationsDuring([&] { result = controller->on_activate(state); });
  EXPECT_EQ(result, controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(allocations, 0u);
  EXPECT_EQ(references.front()->get_optional(), 0.125);
}
class GravityActivation : public ControllerAllocations {
  std::string InitialMode() const override { return "gravity"; }
};

TEST_F(GravityActivation, FirstUpdateUsesGravity) {
  const auto& state = controller->get_node()->get_current_state();
  controller_interface::CallbackReturn result;
  EXPECT_EQ(AllocationsDuring([&] { result = controller->on_activate(state); }), 0u);
  ASSERT_EQ(result, controller_interface::CallbackReturn::SUCCESS);
  CheckCycles(1);
  EXPECT_EQ(commands[3]->get_optional(), 0.0);
  EXPECT_EQ(commands[4]->get_optional(), 0.275);
}
}  // namespace
