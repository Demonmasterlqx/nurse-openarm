// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <memory>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

int main(int argc, char** argv) {
  using JointState = sensor_msgs::msg::JointState;
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("measured_joint_states");
  auto publisher = node->create_publisher<JointState>("joint_states", 10);
  auto subscription = node->create_subscription<JointState>(
      "openarm/raw_joint_states", rclcpp::SensorDataQoS().keep_last(1),
      [publisher](JointState::UniquePtr msg) {
        // Omit unknown joints so TF and MoveIt receive only measured positions.
        const auto joints = msg->name.size();
        if (msg->position.size() != joints || (!msg->velocity.empty() && msg->velocity.size() != joints) ||
            (!msg->effort.empty() && msg->effort.size() != joints)) return;
        size_t count = 0;
        for (size_t i = 0; i < msg->name.size(); ++i) {
          if (!std::isfinite(msg->position[i])) continue;
          if (count != i) {
            msg->name[count] = std::move(msg->name[i]);
            msg->position[count] = msg->position[i];
            if (!msg->velocity.empty()) msg->velocity[count] = msg->velocity[i];
            if (!msg->effort.empty()) msg->effort[count] = msg->effort[i];
          }
          ++count;
        }
        if (count == 0) return;
        msg->name.resize(count);
        msg->position.resize(count);
        if (!msg->velocity.empty()) msg->velocity.resize(count);
        if (!msg->effort.empty()) msg->effort.resize(count);
        publisher->publish(std::move(msg));
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
