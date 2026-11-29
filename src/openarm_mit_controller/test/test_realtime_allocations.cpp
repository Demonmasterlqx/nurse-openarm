// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <array>
#include <cstdlib>
#include <fstream>
#include <future>
#include <iterator>
#include <limits>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include <kdl/treeidsolver_recursive_newton_euler.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>

#include "arm_dynamics.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "openarm_control_msgs/srv/set_control_mode.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "feedforward.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcpputils/scope_exit.hpp"

#include "measure_allocations.hpp"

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
  KDL::Tree tree;
  KDL::Chain chain;
  ASSERT_TRUE(kdl_parser::treeFromFile(TEST_URDF, tree));
  ASSERT_TRUE(tree.getChain("openarm_body_link0", kTip, chain));
  openarm_mit_controller::ArmDynamics dynamics(chain);
  const auto allocations = AllocationsDuring([&] {
    for (int i = 0; i < kCycles; ++i) dynamics.compute(true, true, true);
  });
  EXPECT_EQ(allocations, 0u);
}

std::vector<unsigned int> ArmIndices(const KDL::Tree& tree, const std::string& tip) {
  KDL::Chain arm;
  tree.getChain("openarm_body_link0", tip, arm);
  std::vector<unsigned int> indices;
  for (const auto& link : arm.segments) {
    if (link.getJoint().getType() != KDL::Joint::Fixed)
      indices.push_back(tree.getSegment(link.getName())->second.q_nr);
  }
  return indices;
}

double PotentialEnergy(const KDL::TreeElement& link, const KDL::Frame& frame, const KDL::JntArray& q) {
  const auto& inertia = link.segment.getInertia();
  double energy = 9.81 * inertia.getMass() * (frame * inertia.getCOG()).z();
  for (const auto& child : link.children) {
    const auto& next = child->second;
    const double angle = next.segment.getJoint().getType() == KDL::Joint::Fixed ? 0.0 : q(next.q_nr);
    energy += PotentialEnergy(next, frame * next.segment.pose(angle), q);
  }
  return energy;
}

class ControllerAllocations : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  virtual std::string InitialMode() const { return "impedance"; }

  virtual const char* Urdf() const { return TEST_URDF; }
  virtual const char* Tip() const { return kTip; }

  void SetUp() override {
    controller = loader.createSharedInstance("openarm_mit_controller/MitController");
    std::ifstream urdf(Urdf());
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
        {"joints", joints}, {"tip_link", Tip()}, {"initial_control_mode", InitialMode()},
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
      for (const auto& reference : references) ASSERT_TRUE(reference->set_value(0.15));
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
      auto spin = std::async(std::launch::async, [&] { return executor.spin_until_future_complete(future, 3s); });
      while (spin.wait_for(1ms) != std::future_status::ready) {
        if (controller->get_lifecycle_id() == State::PRIMARY_STATE_ACTIVE) CheckCycles(1);
      }
      ASSERT_EQ(spin.get(), rclcpp::FutureReturnCode::SUCCESS);
      auto response = future.get();
      EXPECT_EQ(response->success, accepted) << response->message;
      EXPECT_FALSE(response->message.empty());
      if (!accepted && request->mode == "impedance")
        EXPECT_NE(response->message.find(controller->get_lifecycle_id() == State::PRIMARY_STATE_ACTIVE ? "JTC" : "active"), std::string::npos);
    };

    // Inverse dynamics on the full tree keeps the two finger branches separate.
    KDL::Tree tree;
    ASSERT_TRUE(kdl_parser::treeFromFile(Urdf(), tree));
    KDL::TreeIdSolver_RNE full_tree(tree, KDL::Vector(0, 0, -9.81));
    const auto n = tree.getNrOfJoints();
    KDL::JntArray q(n), v(n), zero(n), unit(n), gravity_torque(n), moving(n), accelerated(n);
    const auto indices = ArmIndices(tree, Tip());
    for (const auto axis : indices) {
      q(axis) = 0.05;
      v(axis) = 0.125;
    }
    ASSERT_EQ(full_tree.CartToJnt(q, zero, zero, {}, gravity_torque), 0);
    ASSERT_EQ(full_tree.CartToJnt(q, v, zero, {}, moving), 0);
    std::array<double, 7> inertia;
    for (size_t i = 0; i < indices.size(); ++i) {
      const auto axis = indices[i];
      unit(axis) = 1.0;
      ASSERT_EQ(full_tree.CartToJnt(q, zero, unit, {}, accelerated), 0);
      inertia[i] = accelerated(axis) - gravity_torque(axis);
      unit(axis) = 0.0;
    }
    const auto& ctl = controller->get_node();
    const auto values = [&](const char* name) { return ctl->get_parameter(name).as_double_array(); };
    const auto fc = values("friction.fc"), k = values("friction.k");
    const auto fv = values("friction.fv"), fo = values("friction.fo");
    const auto cap = values("max_feedforward_effort"), kp = values("stiffness");
    const auto kd = values("damping"), drag = values("gravity_mode.damping");
    double position_ref = chained ? 0.15 : 0.125;
    double derivative = chained ? 0.15 : 0.0;
    auto check = [&](bool gravity, double static_scale) {
      CheckCycles(1);  // Includes the mode change and adoption of online gains.
      for (size_t i = 0; i < 7; ++i) {
        const auto axis = indices[i];
        double effort = 0.2 * gravity_torque(axis) +
            0.4 * openarm_mit_controller::Friction(v(axis), fc[i], k[i], fv[i], fo[i]);
        if (!gravity) {
          effort += 0.7 * (moving(axis) - gravity_torque(axis)) + 0.8 * inertia[i] * derivative +
                    static_scale * 0.6 * std::tanh((position_ref - q(axis)) / 0.005);
        }
        EXPECT_EQ(commands[i * 5]->get_optional(), gravity ? q(axis) : position_ref);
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
    check(true, 1.0);
    request_mode("unknown", false);
    check(true, 1.0);
    if (chained) {
      request_mode("impedance", false);
      EXPECT_EQ(commands[3]->get_optional(), 0.0);
      for (size_t i = 0; i < 7; ++i) {
        ASSERT_TRUE(references[3*i]->set_value(0.05));
        ASSERT_TRUE(references[3*i + 1]->set_value(0.0));
        ASSERT_TRUE(references[3*i + 2]->set_value(0.0));
      }
    } else {
      using Point = trajectory_msgs::msg::JointTrajectoryPoint;
      auto pub = node->create_publisher<Point>("/left_mit_controller/reference", 1);
      Point drag;
      drag.positions.assign(7, 0.2);
      drag.velocities.assign(7, 0.6);
      drag.accelerations.assign(7, 0.7);
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      do {
        pub->publish(drag);
        executor.spin_some();
        CheckCycles(1);
      } while (*references[1]->get_optional() != 0.6 && std::chrono::steady_clock::now() < deadline);
      ASSERT_EQ(*references[2]->get_optional(), 0.7);
    }
    position_ref = 0.05;
    derivative = 0.0;
    request_mode("impedance", true);
    ASSERT_TRUE(ctl->set_parameter({"friction_static_scale", 0.5}).successful);
    check(false, 0.5);
    EXPECT_EQ(*references[1]->get_optional(), 0.0);
    EXPECT_EQ(*references[2]->get_optional(), 0.0);
    request_mode("gravity", true);
    CheckCycles(1);
    ASSERT_EQ(ctl->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    request_mode("impedance", false);
    ASSERT_TRUE(controller->set_chained_mode(!chained));
    ASSERT_EQ(ctl->activate().id(), State::PRIMARY_STATE_ACTIVE);
    CheckCycles(1);
    EXPECT_EQ(commands[3]->get_optional(), 0.0);
    EXPECT_EQ(commands[4]->get_optional(), drag[0]);
    ASSERT_EQ(ctl->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
    controller->release_interfaces();
    const char* topic = "/left_mit_controller/controller_state";
    ASSERT_EQ(ctl->count_publishers(topic), 1u);
    ASSERT_EQ(ctl->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
    EXPECT_EQ(ctl->count_publishers(topic), 0u);
  }

  void CheckClosedGripperGravity() {
    const auto node = controller->get_node();
    ASSERT_TRUE(node->set_parameters_atomically({{"gravity_scale", 1.0}, {"friction_scale", 0.0},
        {"friction_static_scale", 0.0}, {"coriolis_scale", 0.0}, {"inertia_scale", 0.0}}).successful);
    const std::array<double, 7> pose{0.1, -0.2, 0.3, 0.5, 0.2, -0.2, 0.1};
    for (size_t i = 0; i < pose.size(); ++i) ASSERT_TRUE(states[2 * i]->set_value(pose[i]));
    ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
    CheckCycles(1);

    KDL::Tree tree;
    ASSERT_TRUE(kdl_parser::treeFromFile(Urdf(), tree));
    const auto indices = ArmIndices(tree, Tip());
    KDL::JntArray angles(tree.getNrOfJoints());
    for (size_t i = 0; i < pose.size(); ++i) angles(indices[i]) = pose[i];
    const auto& root = tree.getSegment("openarm_body_link0")->second;
    constexpr double step = 1e-5;
    for (size_t i = 0; i < pose.size(); ++i) {
      auto& angle = angles(indices[i]);
      angle = pose[i] + step;
      const double plus = PotentialEnergy(root, KDL::Frame::Identity(), angles);
      angle = pose[i] - step;
      const double minus = PotentialEnergy(root, KDL::Frame::Identity(), angles);
      angle = pose[i];
      EXPECT_NEAR(*commands[5 * i + 2]->get_optional(), (plus - minus) / (2 * step), 1e-7) << i;
    }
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
TEST_F(ControllerAllocations, V2GravityIncludesClosedFingers) { CheckClosedGripperGravity(); }
class V1Controller : public ControllerAllocations {
  const char* Urdf() const override { return TEST_V1_URDF; }
  const char* Tip() const override { return "openarm_left_hand"; }
};
TEST_F(V1Controller, GravityIncludesClosedFingers) { CheckClosedGripperGravity(); }

TEST_F(ControllerAllocations, RejectsNonfiniteParameterBatchAndRetainsCommands) {
  const auto node = controller->get_node();
  ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  CheckCycles(1);
  const auto effort = commands[2]->get_optional();
  const auto kp = commands[3]->get_optional();
  const auto reject = [&](const rclcpp::Parameter& invalid) {
    const char* companion = invalid.get_name() == "friction_scale" ? "gravity_scale" : "friction_scale";
    const double previous = node->get_parameter(companion).as_double();
    EXPECT_FALSE(node->set_parameters_atomically({{companion, 0.25}, invalid}).successful)
        << invalid.get_name();
    CheckCycles(1);
    EXPECT_EQ(commands[2]->get_optional(), effort);
    EXPECT_EQ(commands[3]->get_optional(), kp);
    EXPECT_EQ(node->get_parameter(companion).as_double(), previous);
  };
  for (const auto* name : {"gravity_scale", "coriolis_scale", "inertia_scale", "friction_scale",
                           "friction_static_scale"}) {
    reject({name, std::numeric_limits<double>::quiet_NaN()});
  }
  for (const auto* name : {"stiffness", "damping", "gravity_mode.damping", "friction.fc",
                           "friction.k", "friction.fv", "friction.fo"}) {
    auto values = node->get_parameter(name).as_double_array();
    values.back() = std::numeric_limits<double>::infinity();
    reject({name, values});
  }
}

TEST_F(ControllerAllocations, DirectPointExpiresIntoLatchedMeasuredHold) {
  auto node = controller->get_node();
  ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  using Point = trajectory_msgs::msg::JointTrajectoryPoint;
  auto source = std::make_shared<rclcpp::Node>("direct_reference_source");
  auto pub = source->create_publisher<Point>("/left_mit_controller/reference", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  Point point;
  point.positions.assign(7, 0.1);
  point.velocities.assign(7, 0.6);
  point.accelerations.assign(7, 0.7);
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  do {
    pub->publish(point);
    executor.spin_once(5ms);
    CheckCycles(1);
  } while (*references[1]->get_optional() != 0.6 && std::chrono::steady_clock::now() < deadline);
  ASSERT_EQ(*commands[1]->get_optional(), 0.6);
  ASSERT_EQ(*references[2]->get_optional(), 0.7);
  std::this_thread::sleep_for(120ms);
  ASSERT_TRUE(states[0]->set_value(0.08));
  CheckCycles(1);
  EXPECT_EQ(*commands[0]->get_optional(), 0.08);
  EXPECT_EQ(*commands[1]->get_optional(), 0.0);
  EXPECT_EQ(*references[2]->get_optional(), 0.0);
  ASSERT_TRUE(states[0]->set_value(0.07));
  CheckCycles(1);
  EXPECT_EQ(*commands[0]->get_optional(), 0.08);
}

TEST_F(ControllerAllocations, ClampsRawHardwarePositionWithoutManagerLimiter) {
  ASSERT_TRUE(controller->set_chained_mode(true));
  ASSERT_EQ(controller->get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_TRUE(references[0]->set_value(9.0));
  ASSERT_TRUE(references[9]->set_value(-9.0));
  CheckCycles(1);
  const auto model = urdf::parseURDFFile(Urdf());
  ASSERT_TRUE(model);
  EXPECT_EQ(*commands[0]->get_optional(), model->getJoint("openarm_left_joint1")->limits->upper);
  EXPECT_EQ(*commands[15]->get_optional(), model->getJoint("openarm_left_joint4")->limits->lower);
}

TEST_F(ControllerAllocations, OnlineScalesApplyOnTheNextTick) {
  const auto node = controller->get_node();
  ASSERT_TRUE(controller->set_chained_mode(true));
  ASSERT_EQ(node->activate().id(), State::PRIMARY_STATE_ACTIVE);
  for (size_t i = 0; i < 7; ++i) ASSERT_TRUE(references[3 * i + 2]->set_value(1.0));
  ASSERT_TRUE(node->set_parameters_atomically({{"gravity_scale", 0.0}, {"coriolis_scale", 0.0},
      {"inertia_scale", 0.0}, {"friction_scale", 0.0}, {"friction_static_scale", 0.0}}).successful);
  for (const auto* scale : {"gravity_scale", "coriolis_scale", "inertia_scale"}) {
    ASSERT_TRUE(node->set_parameter({scale, 1.0}).successful);
    CheckCycles(1);
    EXPECT_NE(*commands[2]->get_optional(), 0.0) << scale;
    ASSERT_TRUE(node->set_parameter({scale, 0.0}).successful);
    CheckCycles(1);
    for (size_t i = 0; i < 7; ++i) EXPECT_EQ(*commands[5 * i + 2]->get_optional(), 0.0);
  }
  using Telemetry = control_msgs::msg::DynamicJointState;
  Telemetry::ConstSharedPtr sample;
  const auto first_zero_tick = time + period;
  auto subscription = node->create_subscription<Telemetry>("~/controller_state", 1,
      [&](Telemetry::ConstSharedPtr msg) {
        if (rclcpp::Time(msg->header.stamp) >= first_zero_tick) sample = std::move(msg);
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!sample && std::chrono::steady_clock::now() < deadline) {
    CheckCycles(1);
    executor.spin_once(10ms);
  }
  ASSERT_TRUE(sample);
  for (const auto& joint : sample->interface_values) EXPECT_EQ(joint.values.at(9), 0.0);
}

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
