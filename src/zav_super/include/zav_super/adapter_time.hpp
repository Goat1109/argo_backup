#pragma once

#include <chrono>
#include <cstdint>

#include <builtin_interfaces/msg/time.hpp>

namespace zav_super {
inline int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

inline int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace zav_super
