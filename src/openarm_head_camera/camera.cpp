#include <libobsensor/ObSensor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <iostream>
#include <sstream>

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::CompressedImage;

static std::shared_ptr<ob::VideoStreamProfile> color_profile(ob::Pipeline &pipeline, int width,
                                                             int height, int fps) {
  auto profiles = pipeline.getStreamProfileList(OB_SENSOR_COLOR);
  std::ostringstream available;
  for (uint32_t index = 0; index < profiles->getCount(); ++index) {
    auto profile = profiles->getProfile(index);
    if (profile->getFormat() != OB_FORMAT_MJPG) continue;
    auto video = profile->as<ob::VideoStreamProfile>();
    if (video->getWidth() == width && video->getHeight() == height && video->getFps() == fps) return video;
    available << ' ' << video->getWidth() << 'x' << video->getHeight() << '@' << video->getFps();
  }
  throw std::runtime_error("No color MJPG profile " + std::to_string(width) + "x" +
                           std::to_string(height) + "@" + std::to_string(fps) + ". Available color MJPG profiles:" +
                           (available.view().empty() ? " none" : available.str()));
}

static CameraInfo camera_info(const ob::VideoStreamProfile &profile) {
  auto intr = profile.getIntrinsic();
  auto dist = profile.getDistortion();
  CameraInfo info;
  info.width = intr.width;
  info.height = intr.height;
  info.header.frame_id = "head_camera_color_optical_frame";
  info.k = {intr.fx, 0, intr.cx, 0, intr.fy, intr.cy, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {intr.fx, 0, intr.cx, 0, 0, intr.fy, intr.cy, 0, 0, 0, 1, 0};
  info.distortion_model = "rational_polynomial";
  info.d = {dist.k1, dist.k2, dist.p1, dist.p2, dist.k3, dist.k4, dist.k5, dist.k6};
  return info;
}

int main(int argc, char **argv) try {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("head_camera");
  auto serial = node->declare_parameter<std::string>("serial", "CP0T963000FC");
  auto width = node->declare_parameter("width", 1280);
  auto height = node->declare_parameter("height", 720);
  auto fps = node->declare_parameter("fps", 30);
  auto qos = rclcpp::QoS(2).best_effort();
  auto images = node->create_publisher<CompressedImage>("~/color/image_raw/compressed", qos);
  auto infos = node->create_publisher<CameraInfo>("~/color/camera_info", qos);
  ob::Context context;
  ob::Pipeline pipeline(context.queryDeviceList()->getDeviceBySN(serial.c_str()));
  auto profile = color_profile(pipeline, width, height, fps);
  auto config = std::make_shared<ob::Config>();
  config->enableStream(profile);
  auto info = camera_info(*profile);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  pipeline.start(config);
  RCLCPP_INFO_STREAM(node->get_logger(), "Orbbec " << serial << " RGB MJPG " << width << 'x' << height
                                                  << '@' << fps << " started");
  while (rclcpp::ok()) {
    auto frames = pipeline.waitForFrameset(2000);
    info.header.stamp = node->now();
    if (!rclcpp::ok()) break;
    if (!frames) throw std::runtime_error("No color frame from Orbbec " + serial + " in 2 s");
    auto frame = frames->getColorFrame();
    CompressedImage image;
    image.header = info.header;
    image.format = "jpeg";
    image.data.assign(frame->getData(), frame->getData() + frame->getDataSize());
    infos->publish(info);
    images->publish(image);
    executor.spin_some();
  }
  pipeline.stop();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
