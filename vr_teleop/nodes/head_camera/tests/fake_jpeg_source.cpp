// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "image_output.hpp"


#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

int main(int argc, char **argv) try {
  using namespace std::chrono;
  std::string path;
  bool inject_bad_frame = false;
  VideoOptions options;
  CLI::App app{"Replay a JPEG at 30 fps"};
  app.add_option("jpeg", path)->envname("JPEG_FILE")->required();
  app.add_flag("--inject-bad-frame", inject_bad_frame, "Send empty and truncated JPEGs between two complete frames");
  options.add_to(app);
  CLI11_PARSE(app, argc, argv);
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error("Cannot open JPEG: " + path);
  }
  const std::vector<uint8_t> jpeg(std::istreambuf_iterator<char>{file}, {});
  ImageOutput output(options, 30);
  auto node = init_dora_node();
  auto stopped = wait_for_stop(std::move(node.events));
  auto next = steady_clock::now();
  while (stopped.wait_until(next) != std::future_status::ready) {
    const auto timestamp = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
    output.send(node, jpeg, timestamp);
    if (inject_bad_frame) {
      constexpr std::uint8_t truncated[] = {0xff, 0xd8};
      output.send(node, {}, timestamp);
      output.send(node, truncated, timestamp);
      inject_bad_frame = false;
    }
    next += nanoseconds(1'000'000'000 / 30);
  }
  stopped.get();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
