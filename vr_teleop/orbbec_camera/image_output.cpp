// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "image_output.hpp"
#include "vaapi_h264.hpp"

extern "C" {
#include <libavcodec/packet.h>
}

#include <stdexcept>
#include <string>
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

void VideoOptions::add_to(CLI::App &app) {
  app.add_option("--codec", codec)->check(CLI::IsMember({"jpeg", "h264"}))->capture_default_str();
  app.add_option("--bitrate", bitrate, "H264 level 3.1 bit rate (bits/s)")
      ->check(CLI::Range(1, 14'000'000))->capture_default_str();
  app.add_option("--gop", gop, "Frames between IDRs")
      ->check(CLI::PositiveNumber)->capture_default_str();
}

ImageOutput::ImageOutput(const VideoOptions &options, int fps) {
  if (options.codec == "h264") {
    h264_ = std::make_unique<VaapiH264>(fps, options.bitrate, options.gop);
  }
}

ImageOutput::~ImageOutput() = default;

void ImageOutput::send(DoraNode &node, std::span<const std::uint8_t> jpeg, std::int64_t timestamp_ns) {
  auto metadata = new_metadata();
  auto data = jpeg;
  bool keyframe = true;
  if (h264_) {
    const auto &packet = h264_->encode(jpeg);
    data = {packet.data, static_cast<std::size_t>(packet.size)};
    keyframe = packet.flags & AV_PKT_FLAG_KEY;
    metadata->set_int("frame_index", packet.pts);
  }
  metadata->set_int("timestamp", timestamp_ns);
  metadata->set_string("encoding", h264_ ? "h264" : "jpeg");
  metadata->set_int("keyframe", keyframe);
  auto result = send_output_with_metadata(node.send_output, "image", {data.data(), data.size()},
                                          std::move(metadata));
  if (!result.error.empty()) {
    throw std::runtime_error(std::string(result.error));
  }
}
