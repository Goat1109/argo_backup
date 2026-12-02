#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <epic_ros2/msg/web_map.hpp>
#include "lidar_map/lidar_map.h"

namespace fast_planner {
class WebMapTelemetry {
public:
  WebMapTelemetry(const LIOInterfaceParam &limits, double min_z, double max_z)
      : min_(limits.global_box_min_boundary_vec_), max_(limits.global_box_max_boundary_vec_),
        min_z_(min_z), max_z_(max_z) {
    const auto &low = limits.global_box_min_boundary_;
    const auto &high = limits.global_box_max_boundary_;
    const double span_x = double(high.x()) - low.x();
    const double span_y = double(high.y()) - low.y();
    if (span_x <= 0 || span_y <= 0) return;

    map_.origin_x = low.x();
    map_.origin_y = low.y();
    map_.cell = std::max({.15, span_x / 1023, span_y / 1023});
    map_.width = std::ceil(span_x / map_.cell);
    map_.height = std::ceil(span_y / map_.cell);
    stride_ = (map_.width + 7) / 8;
    map_.bitmap.resize(stride_ * map_.height);
    map_.path_xy.reserve(2 * max_path_points);
    for (std::size_t i = 0; i < min_.size(); ++i) {
      map_.bounds_xyxy.insert(map_.bounds_xyxy.end(),
                            {min_[i].x(), min_[i].y(), max_[i].x(), max_[i].y()});
    }
    publisher_ = epic_ros::node()->create_publisher<epic_ros2::msg::WebMap>(
        "/epic/web_map", rclcpp::QoS(1).best_effort());
  }

  void observe(const PointVector &points, const Eigen::Vector3f &position,
               const std_msgs::msg::Header &header) {
    using namespace std::chrono_literals;
    if (!publisher_ || !position.allFinite()) return;
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_scan_) {
      next_scan_ = now + 500ms;
      for (const auto &point : points) mark(point);
    }
    if (now >= next_pose_) {
      samplePose(position);
      // Accept a nominal 10 Hz input despite small transport jitter.
      next_pose_ = now + 90ms;
    }
    if (now >= next_publish_) {
      next_publish_ = now + 1s;
      map_.header = header;
      publisher_->publish(map_);
    }
  }

private:
  void mark(const PointType &point) {
    if (!(point.z >= min_z_ && point.z <= max_z_)) return;
    for (std::size_t i = 0; i < min_.size(); ++i) {
      const auto &low = min_[i];
      const auto &high = max_[i];
      if (!(point.x >= low.x() && point.x < high.x() &&
            point.y >= low.y() && point.y < high.y() &&
            point.z >= low.z() && point.z <= high.z())) continue;
      const auto x = static_cast<uint32_t>((point.x - map_.origin_x) / map_.cell);
      const auto y = static_cast<uint32_t>((point.y - map_.origin_y) / map_.cell);
      if (x >= map_.width || y >= map_.height) return;
      auto &byte = map_.bitmap[(map_.height - 1 - y) * stride_ + x / 8];
      const uint8_t bit = 0x80 >> (x % 8);
      if (!(byte & bit)) {
        byte |= bit;
        ++map_.cells;
      }
      return;
    }
  }

  void samplePose(const Eigen::Vector3f &position) {
    map_.pose_x = position.x();
    map_.pose_y = position.y();
    auto &path = map_.path_xy;
    if (!path.empty()) {
      const float dx = path[path.size()-2] - position.x();
      const float dy = path.back() - position.y();
      if (dx * dx + dy * dy < spacing_ * spacing_) return;
    }
    if (path.size() == 2 * max_path_points) {
      // Keep alternate XY pairs from the complete trail.
      for (std::size_t i = 0; i < path.size() / 2; i += 2) {
        path[i] = path[2*i];
        path[i+1] = path[2*i+1];
      }
      path.resize(path.size() / 2);
      spacing_ *= 2.f;
    }
    path.push_back(position.x());
    path.push_back(position.y());
  }

  static constexpr std::size_t max_path_points = 4096;
  const vector<Eigen::Vector3f> &min_, &max_;
  double min_z_, max_z_;
  float spacing_ = .10f;
  std::size_t stride_ = 0;
  epic_ros2::msg::WebMap map_;
  rclcpp::Publisher<epic_ros2::msg::WebMap>::SharedPtr publisher_;
  std::chrono::steady_clock::time_point next_scan_{}, next_pose_{}, next_publish_{};
};
}  // namespace fast_planner
