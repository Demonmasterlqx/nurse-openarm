// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "jpeg_output.hpp"

#include <stdexcept>
#include <thread>
#include <utility>

std::future<void> wait_for_quit(rust::Box<Events> events) {
  // next() blocks. The reader owns the stream so a camera error can exit without waiting for a peer.
  std::packaged_task<void()> listen([events = std::move(events)]() mutable {
    for (;;) {
      switch (event_type(events->next())) {
        case DoraEventType::Input:  // The only input is the quit command.
        case DoraEventType::InputClosed:
        case DoraEventType::AllInputsClosed:
        case DoraEventType::Stop:
          return;
        case DoraEventType::Error:
          throw std::runtime_error("dora input stream failed");
        default:
          break;
      }
    }
  });
  auto stopped = listen.get_future();
  std::thread(std::move(listen)).detach();
  return stopped;
}

void send_jpeg(DoraNode &node, std::span<const std::uint8_t> jpeg, std::int64_t timestamp_ns) {
  auto metadata = new_metadata();
  metadata->set_int("timestamp", timestamp_ns);
  auto result = send_output_with_metadata(node.send_output, "image", {jpeg.data(), jpeg.size()},
                                          std::move(metadata));
  if (!result.error.empty()) {
    throw std::runtime_error(std::string(result.error));
  }
}
