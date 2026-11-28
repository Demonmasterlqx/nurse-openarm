// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <action_msgs/srv/cancel_goal.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

using Trajectory = trajectory_msgs::msg::JointTrajectory;
using Cancel = action_msgs::srv::CancelGoal;
using Stamp = builtin_interfaces::msg::Time;


// Jazzy rclpy omits publisher_gid. Observe the actual DDS writer without interposing
// a relay or a second action server between the gateway and the controllers.
class Observer : public rclcpp::Node {
 public:
  Observer() : Node("vr_command_observer") {
    for (std::string side : {"right", "left"}) {
      auto base = "/" + side + "_joint_trajectory_controller/";
      auto topic = base + "joint_trajectory";
      auto ik = create_publisher<Trajectory>("~/" + side + "/ik", 100);
      auto gateway = create_publisher<Trajectory>("~/" + side + "/gateway", 10);
      subscriptions_.push_back(create_subscription<Trajectory>(topic, 100,
          [this, ik, gateway, topic](Trajectory::UniquePtr msg, const rclcpp::MessageInfo &info) {
            const auto &sample = info.get_rmw_message_info();
            const auto writer = publisher(topic, sample.publisher_gid);
            msg->header.stamp = rclcpp::Time(sample.source_timestamp);
            if (writer == "openarm_vr_ik") ik->publish(*msg);
            if (writer == "command_gateway") gateway->publish(*msg);
          }));
      auto finger_topic = "/" + side + "_gripper_controller/reference";
      using Finger = sensor_msgs::msg::JointState;
      auto ik_finger = create_publisher<Finger>("~/" + side + "/ik_finger", 100);
      auto gateway_finger = create_publisher<Finger>("~/" + side + "/gateway_finger", 10);
      subscriptions_.push_back(create_subscription<std_msgs::msg::Float64>(finger_topic, 100,
          [this, side, ik_finger, gateway_finger, finger_topic](const std_msgs::msg::Float64 &msg,
                                                               const rclcpp::MessageInfo &info) {
            const auto &sample = info.get_rmw_message_info();
            const auto writer = publisher(finger_topic, sample.publisher_gid);
            Finger reference;
            reference.header.stamp = rclcpp::Time(sample.source_timestamp);
            reference.name = {"openarm_" + side + "_finger_joint1"};
            reference.position = {msg.data};
            if (writer == "openarm_vr_ik") ik_finger->publish(reference);
            if (writer == "command_gateway") gateway_finger->publish(reference);
          }));
      auto events = base + "follow_joint_trajectory/_action/cancel_goal/_service_event";
      auto cancel = create_publisher<Stamp>("~/" + side + "/cancel", 10);
      subscriptions_.push_back(create_subscription<Cancel::Event>(events, 10,
          [this, cancel, events](const Cancel::Event &event, const rclcpp::MessageInfo &info) {
            if (event.info.event_type == event.info.REQUEST_SENT && event.request.size() == 1 &&
                event.request[0].goal_info == Cancel::Request().goal_info &&
                publisher(events, info.get_rmw_message_info().publisher_gid) == "command_gateway")
              cancel->publish(event.info.stamp);
          }));
    }
  }

 private:
  std::string publisher(const std::string &topic, const rmw_gid_t &gid) {
    std::array<uint8_t, RMW_GID_STORAGE_SIZE> key;
    std::copy_n(gid.data, key.size(), key.begin());
    auto known = writers_.find(key);
    if (known != writers_.end()) return known->second;
    for (const auto &endpoint : get_publishers_info_by_topic(topic)) {
      if (endpoint.endpoint_gid() == key && (endpoint.node_name() == "command_gateway" ||
          endpoint.node_name() == "openarm_vr_ik")) return writers_[key] = endpoint.node_name();
    }
    return {};
  }
  std::map<std::array<uint8_t, RMW_GID_STORAGE_SIZE>, std::string> writers_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Observer>());
  rclcpp::shutdown();
}
