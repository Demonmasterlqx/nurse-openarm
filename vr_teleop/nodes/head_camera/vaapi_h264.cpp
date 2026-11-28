// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#include "vaapi_h264.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavfilter/buffersink.h>
#include <libavfilter/buffersrc.h>
#include <libavutil/hwcontext.h>
#include <libavutil/opt.h>
}

#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
void check(int status, const char *operation) {
  if (status < 0) {
    char message[AV_ERROR_MAX_STRING_SIZE];
    av_strerror(status, message, sizeof(message));
    throw std::runtime_error(std::string(operation) + ": " + message);
  }
}

AVPixelFormat vaapi_format(AVCodecContext *, const AVPixelFormat *formats) {
  for (; *formats != AV_PIX_FMT_NONE; ++formats) {
    if (*formats == AV_PIX_FMT_VAAPI) return *formats;
  }
  return AV_PIX_FMT_NONE;
}
}  // namespace

VaapiH264::VaapiH264(int fps, int bitrate, int gop) : VaapiH264() {
  const auto *decoder = avcodec_find_decoder(AV_CODEC_ID_MJPEG);
  const auto *encoder = avcodec_find_encoder_by_name("h264_vaapi");
  if (!decoder || !encoder) throw std::runtime_error("FFmpeg requires mjpeg and h264_vaapi");
  decoder_ = avcodec_alloc_context3(decoder);
  encoder_ = avcodec_alloc_context3(encoder);
  frame_ = av_frame_alloc();
  packet_ = av_packet_alloc();
  decoder_->get_format = vaapi_format;
  check(av_hwdevice_ctx_create(&decoder_->hw_device_ctx, AV_HWDEVICE_TYPE_VAAPI,
                               "/dev/dri/renderD128", nullptr, 0), "open VAAPI device");
  check(avcodec_open2(decoder_, decoder, nullptr), "open MJPEG decoder");

  encoder_->time_base = {1, fps};
  encoder_->framerate = {fps, 1};
  encoder_->bit_rate = bitrate;
  encoder_->gop_size = gop;
  encoder_->max_b_frames = 0;
  encoder_->pix_fmt = AV_PIX_FMT_VAAPI;
  encoder_->profile = FF_PROFILE_H264_CONSTRAINED_BASELINE;
  encoder_->level = 31;
  check(av_opt_set_int(encoder_->priv_data, "async_depth", 1, 0), "set VAAPI encode depth");
}

VaapiH264::~VaapiH264() {
  av_packet_free(&packet_);
  av_frame_free(&frame_);
  avcodec_free_context(&encoder_);
  avfilter_graph_free(&graph_);
  avcodec_free_context(&decoder_);
}

void VaapiH264::open_filters_and_encoder() {
  const int blocks = ((frame_->width + 15) / 16) * ((frame_->height + 15) / 16);
  if (blocks > 3600 || blocks * encoder_->framerate.num > 108000) {
    throw std::runtime_error("Camera dimensions or frame rate exceed WebRTC H264 level 3.1");
  }
  // The Orbbec delivers 4:2:2 JPEGs. Convert its decoded surfaces to NV12 on the same GPU.
  graph_ = avfilter_graph_alloc();
  graph_->nb_threads = 1;
  source_ = avfilter_graph_alloc_filter(graph_, avfilter_get_by_name("buffer"), "decoded");
  AVBufferSrcParameters params{};
  params.format = AV_PIX_FMT_VAAPI;
  params.width = frame_->width;
  params.height = frame_->height;
  params.hw_frames_ctx = frame_->hw_frames_ctx;
  params.time_base = encoder_->time_base;
  check(av_buffersrc_parameters_set(source_, &params), "configure decoded surfaces");
  check(avfilter_init_str(source_, nullptr), "open VAAPI source");
  AVFilterContext *scale;
  check(avfilter_graph_create_filter(&scale, avfilter_get_by_name("scale_vaapi"), "nv12",
                                     "format=nv12", nullptr, graph_), "open VAAPI converter");
  check(avfilter_graph_create_filter(&sink_, avfilter_get_by_name("buffersink"), "converted",
                                     nullptr, nullptr, graph_), "open VAAPI sink");
  check(avfilter_link(source_, 0, scale, 0), "link decoder to converter");
  check(avfilter_link(scale, 0, sink_, 0), "link converter to output");
  check(avfilter_graph_config(graph_, nullptr), "configure VAAPI filter graph");
  encoder_->width = frame_->width;
  encoder_->height = frame_->height;
  encoder_->color_range = frame_->color_range;
  encoder_->colorspace = frame_->colorspace;
  encoder_->hw_frames_ctx = av_buffer_ref(av_buffersink_get_hw_frames_ctx(sink_));
  check(avcodec_open2(encoder_, encoder_->codec, nullptr), "open H264 encoder");
}

const AVPacket *VaapiH264::encode(std::span<const std::uint8_t> jpeg) {
  // An empty input packet signals end of stream to FFmpeg.
  if (jpeg.empty()) {
    std::cerr << "Dropping empty MJPEG frame\n";
    return nullptr;
  }
  av_packet_unref(packet_);
  check(av_new_packet(packet_, jpeg.size()), "allocate padded JPEG packet");
  std::memcpy(packet_->data, jpeg.data(), jpeg.size());
  int status = avcodec_send_packet(decoder_, packet_);
  if (status != AVERROR_INVALIDDATA) {
    check(status, "submit JPEG");
    status = avcodec_receive_frame(decoder_, frame_);
  }
  if (status == AVERROR_INVALIDDATA || status == AVERROR(EAGAIN)) {
    std::cerr << "Dropping undecodable MJPEG frame\n";
    return nullptr;
  }
  check(status, "decode JPEG surface");
  if ((frame_->flags & AV_FRAME_FLAG_CORRUPT) || frame_->decode_error_flags) {
    std::cerr << "Dropping corrupt MJPEG frame\n";
    av_frame_unref(frame_);
    return nullptr;
  }
  if (!graph_) open_filters_and_encoder();
  frame_->pts = index_++;
  check(av_buffersrc_add_frame(source_, frame_), "submit JPEG surface");
  check(av_buffersink_get_frame(sink_, frame_), "convert surface to NV12");
  frame_->pict_type = AV_PICTURE_TYPE_NONE;
  check(avcodec_send_frame(encoder_, frame_), "submit NV12 surface");
  av_frame_unref(frame_);
  check(avcodec_receive_packet(encoder_, packet_), "receive H264 access unit");
  return packet_;
}
