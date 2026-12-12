#include "image_output.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <chrono>
#include <iostream>

using namespace std::chrono_literals;
using sensor_msgs::msg::CompressedImage;

int main(int argc, char **argv) try {
  VideoOptions options;
  int fps = 30;
  CLI::App app{"Forward ROS head camera JPEGs to dora"};
  app.add_option("--fps", fps, "Encoder frame rate")->check(CLI::PositiveNumber);
  options.add_to(app);
  CLI11_PARSE(app, argc, argv);

  rclcpp::init(0, nullptr);
  auto ros = std::make_shared<rclcpp::Node>("webxr_head_camera");
  auto node = init_dora_node();
  auto stopped = wait_for_stop(std::move(node.events));
  ImageOutput output(options, fps);
  auto sub = ros->create_subscription<CompressedImage>(
      "/head_camera/color/image_raw/compressed", rclcpp::QoS(2).best_effort(),
      [&](CompressedImage::ConstSharedPtr image) {
        output.send(node, image->data, rclcpp::Time(image->header.stamp).nanoseconds());
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(ros);
  RCLCPP_INFO(ros->get_logger(), "Subscribed to %s for dora (%s)", sub->get_topic_name(), options.codec.c_str());
  while (rclcpp::ok() && stopped.wait_for(0s) != std::future_status::ready) executor.spin_once(100ms);
  if (stopped.wait_for(0s) == std::future_status::ready) stopped.get();
  rclcpp::shutdown();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
