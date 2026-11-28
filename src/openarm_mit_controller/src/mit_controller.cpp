// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <chrono>
#include <thread>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>

#include "arm_dynamics.hpp"
#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "feedforward.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "openarm_control_msgs/srv/set_control_mode.hpp"
#include "openarm_mit_controller/mit_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcpputils/scope_exit.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/string.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace openarm_mit_controller {
namespace {
using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::return_type;
using Point = trajectory_msgs::msg::JointTrajectoryPoint;
using State = control_msgs::msg::DynamicJointState;
using LifecycleState = rclcpp_lifecycle::State;
using Handle = hardware_interface::CommandInterface;
constexpr size_t kJoints = 7;

KDL::RigidBodyInertia ClosedGripperInertia(const KDL::TreeElement& link) {
  auto inertia = link.segment.getInertia();
  for (const auto& child : link.children) {
    const auto& finger = child->second;
    inertia = inertia + finger.segment.pose(0.0) * ClosedGripperInertia(finger);
  }
  return inertia;
}

struct Reference {
  double position, velocity, acceleration;
};
using References = std::array<Reference, kJoints>;
enum class Mode { Impedance = 0, Gravity = 1 };
using SetMode = openarm_control_msgs::srv::SetControlMode;
using ModeMsg = std_msgs::msg::String;
using Clock = std::chrono::steady_clock;
struct DirectReference {
  References values{};
  Clock::time_point received{};
};
using ReferenceBox = realtime_tools::RealtimeThreadSafeBox<DirectReference>;

InterfaceConfiguration JointInterfaces(
    const std::vector<std::string>& joints,
    std::initializer_list<const char*> interfaces) {
  InterfaceConfiguration config{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto& joint : joints) {
    for (const auto* interface : interfaces)
      config.names.push_back(joint + "/" + interface);
  }
  return config;
}

bool ValidField(const std::vector<double>& values, bool optional) {
  return (optional && values.empty()) ||
         (values.size() == kJoints &&
          std::all_of(values.begin(), values.end(),
                      [](double v) { return std::isfinite(v); }));
}
}  // namespace

class MitController
    : public controller_interface::ChainableControllerInterface {
 public:
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const LifecycleState&) override;
  CallbackReturn on_activate(const LifecycleState&) override;
  CallbackReturn on_deactivate(const LifecycleState&) override;
  CallbackReturn on_cleanup(const LifecycleState&) override;
  InterfaceConfiguration command_interface_configuration() const override {
    return commands_;
  }
  InterfaceConfiguration state_interface_configuration() const override {
    return states_;
  }

 private:
  std::vector<Handle::SharedPtr> on_export_reference_interfaces_list() override;
  return_type update_reference_from_subscribers(
      const rclcpp::Time&, const rclcpp::Duration&) override;
  return_type update_and_write_commands(const rclcpp::Time&,
                                        const rclcpp::Duration&) override;
  bool SetReferences(const References& references);
  bool SetMeasuredHold();
  bool ConfigureDynamics();

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
  InterfaceConfiguration commands_, states_;
  std::optional<ArmDynamics> dynamics_;
  Mode mode_{Mode::Impedance};
  std::array<double, kJoints> lower_{}, upper_{};
  Clock::time_point last_input_{};
  bool direct_streaming_{};
  std::mutex mode_mutex_;
  enum class Request { Idle, Gravity, Impedance, Applied, Unsafe, Inactive };
  Request request_{Request::Inactive};
  std::optional<Mode> published_mode_;
  rclcpp::Service<SetMode>::SharedPtr mode_service_;
  std::unique_ptr<realtime_tools::RealtimePublisher<ModeMsg>> mode_publisher_;
  std::shared_ptr<ReferenceBox> input_;
  rclcpp::Subscription<Point>::SharedPtr subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> publisher_;
};

CallbackReturn MitController::on_init() {
  param_listener_ = std::make_shared<ParamListener>(get_node());
  return CallbackReturn::SUCCESS;
}

bool MitController::ConfigureDynamics() {
  const auto& urdf = get_robot_description();
  KDL::Tree tree;
  KDL::Chain chain;
  const auto logger = get_node()->get_logger();
  auto robot = urdf::parseURDF(urdf);
  if (!robot || !kdl_parser::treeFromUrdfModel(*robot, tree) ||
      !tree.getChain(params_.root_link, params_.tip_link, chain)) {
    RCLCPP_ERROR(logger, "Cannot build KDL chain %s -> %s",
                 params_.root_link.c_str(), params_.tip_link.c_str());
    return false;
  }
  RCLCPP_INFO(logger, "KDL chain %s -> %s: %u joints",
              params_.root_link.c_str(), params_.tip_link.c_str(),
              chain.getNrOfJoints());
  if (chain.getNrOfJoints() != params_.joints.size()) {
    RCLCPP_ERROR(logger, "Expected %zu joints", params_.joints.size());
    return false;
  }
  size_t index = 0;
  for (const auto& segment : chain.segments) {
    const auto& joint = segment.getJoint();
    if (joint.getType() == KDL::Joint::Fixed) continue;
    const auto& configured_joint = params_.joints[index];
    if (joint.getName() != configured_joint) {
      RCLCPP_ERROR(logger, "KDL joint %s differs from configured joint %s",
                   joint.getName().c_str(), configured_joint.c_str());
      return false;
    }
    const auto limits = robot->getJoint(configured_joint)->limits;
    if (!limits) {
      RCLCPP_ERROR(logger, "Missing position limits for %s", configured_joint.c_str());
      return false;
    }
    lower_[index] = limits->lower;
    upper_[index++] = limits->upper;
  }

  chain.segments.back().setInertia(ClosedGripperInertia(tree.getSegment(params_.tip_link)->second));
  dynamics_.emplace(chain);
  return true;
}

CallbackReturn MitController::on_configure(const LifecycleState&) {
  params_ = param_listener_->get_params();
  if (!ConfigureDynamics()) return CallbackReturn::ERROR;
  mode_ = params_.initial_control_mode == "gravity" ? Mode::Gravity : Mode::Impedance;
  commands_ = JointInterfaces(params_.joints,
                              {"position", "velocity", "effort", "kp", "kd"});
  states_ = JointInterfaces(params_.joints, {"position", "velocity"});

  input_ = std::make_shared<ReferenceBox>();
  subscription_ = get_node()->create_subscription<Point>(
      "~/reference", 1,
      [input = input_,
       logger = get_node()->get_logger()](const Point& point) {
        if (!ValidField(point.positions, false) ||
            !ValidField(point.velocities, true) ||
            !ValidField(point.accelerations, true)) {
          RCLCPP_WARN(logger,
                      "Expected seven finite positions and zero or seven "
                      "finite derivatives");
          return;
        }
        References references{};
        for (size_t i = 0; i < kJoints; ++i) {
          references[i].position = point.positions[i];
          if (!point.velocities.empty())
            references[i].velocity = point.velocities[i];
          if (!point.accelerations.empty())
            references[i].acceleration = point.accelerations[i];
        }
        input->set({references, Clock::now()});
      });

  mode_service_ = get_node()->create_service<SetMode>(
      "~/set_control_mode", [this](SetMode::Request::ConstSharedPtr request,
                                  SetMode::Response::SharedPtr response) {
        if (request->mode != "gravity" && request->mode != "impedance") {
          response->message = "Expected impedance or gravity";
          return;
        }
        std::unique_lock lock(mode_mutex_);
        if (request_ == Request::Inactive) {
          response->message = "Controller is not active";
          return;
        }
        const auto pending = request->mode == "gravity" ? Request::Gravity : Request::Impedance;
        request_ = pending;
        const auto deadline = Clock::now() + std::chrono::milliseconds(100);
        while (request_ == pending && Clock::now() < deadline) {
          lock.unlock();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          lock.lock();
        }
        response->success = request_ == Request::Applied;
        if (response->success) response->message = "Accepted " + request->mode;
        else if (request_ == Request::Unsafe) response->message = "Hold JTC at measured position first";
        else response->message = "No active control tick applied the request";
        if (request_ != Request::Inactive) request_ = Request::Idle;
      });
  mode_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<ModeMsg>>(
      get_node()->create_publisher<ModeMsg>("~/control_mode", rclcpp::QoS(1).transient_local()));
  {
    std::lock_guard lock(mode_publisher_->get_mutex());
    mode_publisher_->msg_.data.reserve(sizeof("impedance") - 1);
  }
  publisher_ = std::make_unique<realtime_tools::RealtimePublisher<State>>(
      get_node()->create_publisher<State>("~/controller_state",
                                          rclcpp::SystemDefaultsQoS()));
  std::lock_guard lock(publisher_->get_mutex());
  auto& state = publisher_->msg_;
  state.joint_names = params_.joints;
  state.interface_values.resize(kJoints);
  for (auto& joint : state.interface_values) {
    joint.interface_names = {"reference/position",
                             "reference/velocity",
                             "reference/acceleration",
                             "feedback/position",
                             "feedback/velocity",
                             "effort",
                             "kp",
                             "kd",
                             "mode",
                             "gravity"};
    joint.values.resize(joint.interface_names.size());
  }
  return CallbackReturn::SUCCESS;
}

std::vector<Handle::SharedPtr>
MitController::on_export_reference_interfaces_list() {
  std::vector<Handle::SharedPtr> handles;
  for (const auto& joint : params_.joints) {
    const auto prefix = get_node()->get_name() + std::string("/") + joint;
    for (const auto* name : {"position", "velocity", "acceleration"}) {
      handles.push_back(std::make_shared<Handle>(prefix, name));
    }
  }
  return handles;
}

bool MitController::SetReferences(const References& references) {
  for (size_t i = 0; i < kJoints; ++i) {
    const auto* handle = &ordered_exported_reference_interfaces_[3 * i];
    const auto& ref = references[i];
    if (!handle[0]->set_value(ref.position) ||
        !handle[1]->set_value(ref.velocity) ||
        !handle[2]->set_value(ref.acceleration))
      return false;
  }
  return true;
}

bool MitController::SetMeasuredHold() {
  References hold{};
  for (size_t i = 0; i < kJoints; ++i) {
    const auto position = state_interfaces_[2 * i].get_optional();
    if (!position) return false;
    hold[i].position = *position;
  }
  return SetReferences(hold);
}

CallbackReturn MitController::on_activate(const LifecycleState&) {
  if (!SetMeasuredHold()) return CallbackReturn::ERROR;
  last_input_ = Clock::now();
  direct_streaming_ = false;
  std::lock_guard lock(mode_mutex_);
  request_ = Request::Idle;
  published_mode_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MitController::on_deactivate(const LifecycleState&) {
  std::lock_guard lock(mode_mutex_);
  request_ = Request::Inactive;
  return CallbackReturn::SUCCESS;
}

CallbackReturn MitController::on_cleanup(const LifecycleState&) {
  mode_service_.reset();
  mode_publisher_.reset();
  subscription_.reset();
  input_.reset();
  publisher_.reset();
  dynamics_.reset();
  return CallbackReturn::SUCCESS;
}

return_type MitController::update_reference_from_subscribers(
    const rclcpp::Time&, const rclcpp::Duration&) {
  auto latest = input_->try_get();
  const auto now = Clock::now();
  const auto timeout = std::chrono::duration<double>(params_.direct_reference_timeout);
  if (latest && latest->received > last_input_ && now - latest->received <= timeout) {
    if (!SetReferences(latest->values)) return return_type::ERROR;
    last_input_ = latest->received;
    direct_streaming_ = true;
  }
  if (direct_streaming_ && now - last_input_ > timeout) {
    if (!SetMeasuredHold()) return return_type::ERROR;
    direct_streaming_ = false;
  }
  return return_type::OK;
}

return_type MitController::update_and_write_commands(const rclcpp::Time& time,
                                                     const rclcpp::Duration&) {
  param_listener_->try_update_params(params_);
  auto& model = *dynamics_;
  for (size_t i = 0; i < kJoints; ++i) {
    const auto position = state_interfaces_[2 * i].get_optional();
    const auto velocity = state_interfaces_[2 * i + 1].get_optional();
    if (!position || !velocity) return return_type::ERROR;
    model.position(i) = *position;
    model.velocity(i) = *velocity;
  }
  {
    std::unique_lock lock(mode_mutex_, std::try_to_lock);
    if (lock && (request_ == Request::Gravity || request_ == Request::Impedance)) {
      const auto next = request_ == Request::Gravity ? Mode::Gravity : Mode::Impedance;
      if (mode_ == Mode::Gravity && next == Mode::Impedance) {
        if (is_in_chained_mode()) {
          for (size_t i = 0; i < kJoints; ++i) {
            const auto ref = ordered_exported_reference_interfaces_[3 * i]->get_optional();
            if (!ref || !(std::abs(*ref - model.position(i)) <= params_.impedance_handoff_tolerance)) {
              request_ = Request::Unsafe;
              break;
            }
          }
        } else {
          if (!SetMeasuredHold()) return return_type::ERROR;
          last_input_ = Clock::now();  // Ignore direct samples received before this handoff.
          direct_streaming_ = false;
        }
      }
      if (request_ != Request::Unsafe) {
        mode_ = next;
        request_ = Request::Applied;
      }
    }
  }
  const Mode mode = mode_;
  const bool use_gravity = params_.gravity_scale != 0.0;
  const bool use_coriolis = mode == Mode::Impedance && params_.coriolis_scale != 0.0;
  const bool use_inertia = mode == Mode::Impedance && params_.inertia_scale != 0.0;
  model.compute(use_gravity, use_coriolis, use_inertia);
  const bool publish = publisher_->trylock();
  auto unlock_on_error = rcpputils::make_scope_exit([&] {
    if (publish) publisher_->unlock();
  });
  for (size_t i = 0; i < kJoints; ++i) {
    Reference target{std::clamp(model.position(i), lower_[i], upper_[i]), 0.0, 0.0};
    const auto& f = params_.friction;
    const double gravity = use_gravity ? model.gravity(i) : 0.0;
    double friction = 0.0;
    if (params_.friction_scale != 0.0)
      friction = params_.friction_scale *
                 Friction(model.velocity(i), f.fc[i], f.k[i], f.fv[i], f.fo[i]);
    double coriolis = 0.0, inertia = 0.0;
    double kp = 0.0, kd = params_.gravity_mode.damping[i];
    if (mode == Mode::Impedance) {
      const auto* ref = &ordered_exported_reference_interfaces_[3 * i];
      const auto qd = ref[0]->get_optional();
      const auto vd = ref[1]->get_optional();
      const auto ad = ref[2]->get_optional();
      if (!qd || !vd || !ad) return return_type::ERROR;
      target = {std::clamp(*qd, lower_[i], upper_[i]), *vd, *ad};
      kp = params_.stiffness[i];
      kd = params_.damping[i];
      if (params_.friction_static_scale != 0.0)
        friction += params_.friction_static_scale *
                    StaticFriction(target.position - model.position(i), f.breakaway[i], f.static_error[i]);
      if (use_coriolis) coriolis = params_.coriolis_scale * model.coriolis(i);
      if (use_inertia) inertia = params_.inertia_scale * model.mass(i, i) * *ad;
    }
    const double effort = Feedforward(params_.gravity_scale * gravity, coriolis,
                                      friction, inertia, params_.max_feedforward_effort[i]);
    auto* command = &command_interfaces_[5 * i];
    if (!command[0].set_value(target.position) ||
        !command[1].set_value(target.velocity) ||
        !command[2].set_value(effort) || !command[3].set_value(kp) ||
        !command[4].set_value(kd))
      return return_type::ERROR;
    if (publish) {
      auto& values = publisher_->msg_.interface_values[i].values;
      values[0] = target.position;
      values[1] = target.velocity;
      values[2] = target.acceleration;
      values[3] = model.position(i);
      values[4] = model.velocity(i);
      values[5] = effort;
      values[6] = kp;
      values[7] = kd;
      values[8] = static_cast<double>(mode);
      values[9] = gravity;
    }
  }
  if (published_mode_ != mode && mode_publisher_->trylock()) {
    mode_publisher_->msg_.data = mode == Mode::Gravity ? "gravity" : "impedance";
    mode_publisher_->unlockAndPublish();
    published_mode_ = mode;
  }
  if (publish) {
    publisher_->msg_.header.stamp = time;
    unlock_on_error.cancel();
    publisher_->unlockAndPublish();
  }
  return return_type::OK;
}
}  // namespace openarm_mit_controller

PLUGINLIB_EXPORT_CLASS(openarm_mit_controller::MitController,
                       controller_interface::ChainableControllerInterface)
