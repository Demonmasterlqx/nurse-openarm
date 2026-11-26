// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "jpeg_output.hpp"

#include <CLI/CLI.hpp>

#include <chrono>
#include <fstream>
#include <iostream>
#include <iterator>
#include <vector>

int main(int argc, char **argv) try {
  using namespace std::chrono;
  std::string path;
  CLI::App app{"Replay a JPEG at 30 fps"};
  app.add_option("jpeg", path)->envname("JPEG_FILE")->required();
  CLI11_PARSE(app, argc, argv);
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error("Cannot open JPEG: " + path);
  }
  const std::vector<uint8_t> jpeg(std::istreambuf_iterator<char>{file}, {});
  auto node = init_dora_node();
  auto stopped = wait_for_quit(std::move(node.events));
  auto next = steady_clock::now();
  while (stopped.wait_until(next) != std::future_status::ready) {
    send_jpeg(node, jpeg, duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
    next += nanoseconds(1'000'000'000 / 30);
  }
  stopped.get();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
