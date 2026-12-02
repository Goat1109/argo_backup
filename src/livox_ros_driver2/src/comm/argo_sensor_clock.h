#pragma once

#include <cstdint>
#include <ctime>

namespace livox_ros {

inline int64_t RawClockNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
  return int64_t{ts.tv_sec} * 1000000000 + ts.tv_nsec;
}

}  // namespace livox_ros
