// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "image_output.hpp"

#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace std::chrono_literals;

static std::shared_ptr<ob::StreamProfile> color_profile(ob::Pipeline &pipeline, unsigned width,
                                                        unsigned height, unsigned fps) {
  auto profiles = pipeline.getStreamProfileList(OB_SENSOR_COLOR);
  std::ostringstream available;
  for (uint32_t i = 0; i < profiles->getCount(); ++i) {
    auto profile = profiles->getProfile(i);
    if (profile->getFormat() != OB_FORMAT_MJPG) {
      continue;
    }
    auto video = profile->as<ob::VideoStreamProfile>();
    if (video->getWidth() == width && video->getHeight() == height && video->getFps() == fps) {
      return profile;
    }
    available << ' ' << video->getWidth() << 'x' << video->getHeight() << '@' << video->getFps();
  }
  throw std::runtime_error("No color MJPG profile " + std::to_string(width) + "x" +
                           std::to_string(height) + "@" + std::to_string(fps) +
                           ". Available color MJPG profiles:" +
                           (available.view().empty() ? " none" : available.str()));
}

int main(int argc, char **argv) try {
  std::string serial;
  unsigned width = 1280, height = 720, fps = 30;
  VideoOptions options;
  CLI::App app{"Publish native Orbbec color video to dora"};
  app.add_option("--serial", serial)->required();
  app.add_option("--width", width)->capture_default_str();
  app.add_option("--height", height)->capture_default_str();
  app.add_option("--fps", fps)->capture_default_str();
  options.add_to(app);
  CLI11_PARSE(app, argc, argv);

  ImageOutput output(options, fps);
  auto node = init_dora_node();
  ob::Context context;
  ob::Pipeline pipeline(context.queryDeviceList()->getDeviceBySN(serial.c_str()));
  auto config = std::make_shared<ob::Config>();
  config->enableStream(color_profile(pipeline, width, height, fps));
  auto stopped = wait_for_stop(std::move(node.events));
  pipeline.start(config);
  for (;;) {
    auto frames = pipeline.waitForFrameset(2000);
    if (stopped.wait_for(0s) == std::future_status::ready) {
      break;
    }
    if (!frames) {
      pipeline.stop();
      throw std::runtime_error("No color frame from Orbbec " + serial + " in 2 s");
    }
    auto frame = frames->getColorFrame();
    output.send(node, {frame->getData(), frame->getDataSize()}, frame->getSystemTimeStampUs() * 1000);
  }
  pipeline.stop();
  stopped.get();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
