// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller/dynamics.hpp"
#include "controller_interface/chainable_controller_interface.hpp"
#include "feedforward.hpp"
#include "openarm_control_msgs/srv/set_control_mode.hpp"
#include "openarm_mit_controller/mit_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcpputils/filesystem_helper.hpp"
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
using JointValues = std::array<double, kJoints>;

struct Reference {
  double position, velocity, acceleration;
};
using References = std::array<Reference, kJoints>;
enum class Mode { Impedance = 0, Gravity = 1 };
using SetMode = openarm_control_msgs::srv::SetControlMode;
using ModeMsg = std_msgs::msg::String;
using ReferenceBox = realtime_tools::RealtimeThreadSafeBox<References>;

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
  bool ConfigureDynamics();

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
  InterfaceConfiguration commands_, states_;
  std::unique_ptr<Dynamics> dynamics_;
  JointValues position_, velocity_, gravity_, coriolis_, inertia_;
  JointValues static_friction_;
  std::atomic<Mode> requested_mode_{Mode::Impedance};
  std::optional<Mode> published_mode_;
  rclcpp::Service<SetMode>::SharedPtr mode_service_;
  std::unique_ptr<realtime_tools::RealtimePublisher<ModeMsg>> mode_publisher_;
  std::shared_ptr<ReferenceBox> input_;
  rclcpp::Subscription<Point>::SharedPtr subscription_;
  std::unique_ptr<realtime_tools::RealtimePublisher<State>> publisher_;
};

CallbackReturn MitController::on_init() {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.description = "Seven breakaway torques in N m";
  get_node()->declare_parameter("friction.static",
                                std::vector<double>(kJoints, 0.0), descriptor);
  param_listener_ = std::make_shared<ParamListener>(get_node());
  return CallbackReturn::SUCCESS;
}

bool MitController::ConfigureDynamics() {
  const auto& urdf = get_robot_description();
  KDL::Tree tree;
  KDL::Chain chain;
  const auto logger = get_node()->get_logger();
  if (!kdl_parser::treeFromString(urdf, tree) ||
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
    const auto& configured_joint = params_.joints[index++];
    if (joint.getName() != configured_joint) {
      RCLCPP_ERROR(logger, "KDL joint %s differs from configured joint %s",
                   joint.getName().c_str(), configured_joint.c_str());
      return false;
    }
  }

  const auto dir = rcpputils::fs::create_temp_directory(get_node()->get_name());
  RCPPUTILS_SCOPE_EXIT(rcpputils::fs::remove_all(dir));
  const auto path = (dir / "robot.urdf").string();
  std::ofstream file(path);
  file << urdf;
  file.close();
  if (!file) {
    RCLCPP_ERROR(logger, "Cannot write robot description to %s", path.c_str());
    return false;
  }
  dynamics_ = std::make_unique<Dynamics>(
      path, params_.root_link, std::vector<std::string>{params_.tip_link});
  return dynamics_->Init();
}

CallbackReturn MitController::on_configure(const LifecycleState&) {
  params_ = param_listener_->get_params();
  const auto fs = get_node()->get_parameter("friction.static").as_double_array();
  if (!ValidField(fs, false) ||
      std::any_of(fs.begin(), fs.end(), [](double v) { return v < 0; })) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "friction.static requires seven finite nonnegative torques");
    return CallbackReturn::ERROR;
  }
  const auto& es = params_.friction.static_error;
  if (!std::all_of(es.begin(), es.end(),
                   [](double v) { return std::isfinite(v) && v > 0; })) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "friction.static_error values must be finite and positive");
    return CallbackReturn::ERROR;
  }
  std::copy(fs.begin(), fs.end(), static_friction_.begin());
  if (!ConfigureDynamics()) return CallbackReturn::ERROR;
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
        input->set(references);
      });

  mode_service_ = get_node()->create_service<SetMode>(
      "~/set_control_mode", [this](SetMode::Request::ConstSharedPtr request,
                                  SetMode::Response::SharedPtr response) {
        if (request->mode == "gravity") {
          requested_mode_.store(Mode::Gravity);
        } else if (request->mode == "impedance") {
          requested_mode_.store(Mode::Impedance);
        } else {
          response->message = "Expected impedance or gravity";
          return;
        }
        response->success = true;
        response->message = "Requested " + request->mode;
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
                             "mode"};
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

CallbackReturn MitController::on_activate(const LifecycleState&) {
  References hold{};
  for (size_t i = 0; i < kJoints; ++i) {
    const auto position = state_interfaces_[2 * i].get_optional();
    if (!position) return CallbackReturn::ERROR;
    hold[i].position = *position;
  }
  if (!SetReferences(hold)) return CallbackReturn::ERROR;
  input_->set(hold);
  requested_mode_.store(params_.initial_control_mode == "gravity"
                            ? Mode::Gravity : Mode::Impedance);
  published_mode_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn MitController::on_cleanup(const LifecycleState&) {
  mode_service_.reset();
  mode_publisher_.reset();
  subscription_.reset();
  input_.reset();
  return CallbackReturn::SUCCESS;
}

return_type MitController::update_reference_from_subscribers(
    const rclcpp::Time&, const rclcpp::Duration&) {
  auto latest = input_->try_get();
  if (latest && !SetReferences(*latest)) return return_type::ERROR;
  return return_type::OK;
}

return_type MitController::update_and_write_commands(const rclcpp::Time& time,
                                                     const rclcpp::Duration&) {
  param_listener_->try_update_params(params_);
  const Mode mode = requested_mode_.load();
  for (size_t i = 0; i < kJoints; ++i) {
    const auto position = state_interfaces_[2 * i].get_optional();
    const auto velocity = state_interfaces_[2 * i + 1].get_optional();
    if (!position || !velocity) return return_type::ERROR;
    position_[i] = *position;
    velocity_[i] = *velocity;
  }
  dynamics_->GetGravity(position_.data(), gravity_.data());
  if (mode == Mode::Impedance) {
    dynamics_->GetCoriolis(position_.data(), velocity_.data(), coriolis_.data());
    dynamics_->GetMassMatrixDiagonal(position_.data(), inertia_.data());
  }
  const bool publish = publisher_->trylock();
  auto unlock_on_error = rcpputils::make_scope_exit([&] {
    if (publish) publisher_->unlock();
  });
  for (size_t i = 0; i < kJoints; ++i) {
    Reference target{position_[i], 0.0, 0.0};
    const auto& f = params_.friction;
    double friction = params_.friction_scale *
        Friction(velocity_[i], f.fc[i], f.k[i], f.fv[i], f.fo[i]);
    double coriolis = 0.0, inertia = 0.0;
    double kp = 0.0, kd = params_.gravity_mode.damping[i];
    if (mode == Mode::Impedance) {
      const auto* ref = &ordered_exported_reference_interfaces_[3 * i];
      const auto qd = ref[0]->get_optional();
      const auto vd = ref[1]->get_optional();
      const auto ad = ref[2]->get_optional();
      if (!qd || !vd || !ad) return return_type::ERROR;
      target = {*qd, *vd, *ad};
      kp = params_.stiffness[i];
      kd = params_.damping[i];
      friction += params_.friction_static_scale *
                  StaticFriction(*qd - position_[i], static_friction_[i], f.static_error[i]);
      coriolis = params_.coriolis_scale * coriolis_[i];
      inertia = params_.inertia_scale * inertia_[i] * *ad;
    }
    const double effort = Feedforward(params_.gravity_scale * gravity_[i], coriolis,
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
      values[3] = position_[i];
      values[4] = velocity_[i];
      values[5] = effort;
      values[6] = kp;
      values[7] = kd;
      values[8] = static_cast<double>(mode);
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
