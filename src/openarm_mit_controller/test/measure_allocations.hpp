// Copyright 2026 linge
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <cstdlib>
#include <new>
#include "rcpputils/scope_exit.hpp"

namespace {
// The ROS middleware and RealtimePublisher have their own non-RT threads.
thread_local size_t* allocation_count = nullptr;

void CountAllocation() {
  if (allocation_count) ++*allocation_count;
}

template <class Function>
size_t AllocationsDuring(Function run) {
  size_t count = 0;
  allocation_count = &count;
  RCPPUTILS_SCOPE_EXIT(allocation_count = nullptr);
  run();
  return count;
}
}  // namespace

// Eigen in the system KDL shared library calls malloc directly. Interpose the
// glibc entry points in this executable so those calls and C++ new count once.
extern "C" void* __libc_malloc(size_t) noexcept;
extern "C" void* __libc_calloc(size_t, size_t) noexcept;
extern "C" void* __libc_realloc(void*, size_t) noexcept;
extern "C" void* malloc(size_t size) noexcept {
  CountAllocation();
  return __libc_malloc(size);
}
extern "C" void* calloc(size_t n, size_t size) noexcept {
  CountAllocation();
  return __libc_calloc(n, size);
}
extern "C" void* realloc(void* ptr, size_t size) noexcept {
  CountAllocation();
  return __libc_realloc(ptr, size);
}

void* operator new(size_t size) {
  if (void* ptr = std::malloc(size ? size : 1)) return ptr;
  throw std::bad_alloc();
}
void* operator new[](size_t size) { return ::operator new(size); }
void* operator new(size_t size, std::align_val_t align) {
  void* ptr;
  if (posix_memalign(&ptr, static_cast<size_t>(align), size ? size : 1) != 0)
    throw std::bad_alloc();
  CountAllocation();
  return ptr;
}
void* operator new[](size_t size, std::align_val_t align) {
  return ::operator new(size, align);
}
void operator delete(void* ptr) noexcept { std::free(ptr); }
void operator delete[](void* ptr) noexcept { std::free(ptr); }
void operator delete(void* ptr, size_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, size_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete(void* ptr, size_t, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void* ptr, size_t, std::align_val_t) noexcept { std::free(ptr); }

