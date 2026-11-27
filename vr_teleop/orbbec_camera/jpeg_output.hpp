// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "dora-node-api.h"

#include <cstdint>
#include <future>
#include <span>

std::future<void> wait_for_quit(rust::Box<Events> events);
void send_jpeg(DoraNode &node, std::span<const std::uint8_t> jpeg, std::int64_t timestamp_ns);
