// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <span>

struct AVCodecContext;
struct AVFilterContext;
struct AVFilterGraph;
struct AVFrame;
struct AVPacket;

class VaapiH264 {
 public:
  VaapiH264(int fps, int bitrate, int gop);
  VaapiH264(const VaapiH264 &) = delete;
  VaapiH264 &operator=(const VaapiH264 &) = delete;
  ~VaapiH264();
  const AVPacket &encode(std::span<const std::uint8_t> jpeg);

 private:
  VaapiH264() = default;
  void open_filters_and_encoder();
  AVCodecContext *decoder_ = nullptr, *encoder_ = nullptr;
  AVFilterGraph *graph_ = nullptr;
  AVFilterContext *source_ = nullptr, *sink_ = nullptr;
  AVPacket *packet_ = nullptr;
  AVFrame *frame_ = nullptr;
  std::int64_t index_ = 0;
};
