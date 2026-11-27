// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "dora-node-api.h"

#include <CLI/CLI.hpp>

#include <cstdint>
#include <future>
#include <memory>
#include <span>
#include <string>

std::future<void> wait_for_quit(rust::Box<Events> events);

struct VideoOptions {
  std::string codec = "jpeg";
  int bitrate = 4'000'000;
  int gop = 30;
  void add_to(CLI::App &app);
};

class ImageOutput {
 public:
  ImageOutput(const VideoOptions &options, int fps);
  ~ImageOutput();
  void send(DoraNode &node, std::span<const std::uint8_t> jpeg, std::int64_t timestamp_ns);

 private:
  std::unique_ptr<class VaapiH264> h264_;
};
