#include <cmath>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <utility>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "zav_super/adapter_time.hpp"
#include "zav_super/direct_super_lio.h"

namespace {
using Odom = nav_msgs::msg::Odometry;
using zav_super::stamp_ns;

int64_t rawClockNs() {
  timespec time{};
  if (clock_gettime(CLOCK_MONOTONIC_RAW, &time) != 0)
    throw std::runtime_error("Could not read CLOCK_MONOTONIC_RAW");
  return int64_t(time.tv_sec) * 1000000000 + time.tv_nsec;
}

const char *validate(const Odom &message) {
  if (message.header.frame_id != "world" ||
      (!message.child_frame_id.empty() && message.child_frame_id != "imu"))
    return "BLOCKED: unexpected Super-LIO frames";
  const auto &p = message.pose.pose.position;
  const auto &q = message.pose.pose.orientation;
  const auto &v = message.twist.twist.linear;
  const auto &w = message.twist.twist.angular;
  const double position[]{p.x, p.y, p.z};
  const double velocity[]{v.x, v.y, v.z};
  const double angular[]{w.x, w.y, w.z};
  if (!zav_lio_finite3(position) || !zav_lio_finite3(velocity) || !zav_lio_finite3(angular))
    return "BLOCKED: nonfinite Super-LIO sample";
  const double quaternion[]{q.w, q.x, q.y, q.z};
  if (!zav_lio_valid_quat(zav_lio_quat_norm_sq(quaternion)))
    return "BLOCKED: invalid quaternion norm";
  return nullptr;
}

class LioAdapter final : public rclcpp::Node {
public:
  LioAdapter() : Node("super_lio_ev_adapter") {
    const auto max_age = declare_parameter("max_correction_age_s", 0.25);
    if (!std::isfinite(max_age) || max_age <= 0. || max_age >= 9.22e9)
      throw std::invalid_argument("max correction age must be positive and representable");
    max_age_ns_ = static_cast<int64_t>(max_age * 1e9);
    raw_timestamps_ = declare_parameter("raw_timestamps", false);
    const auto qos = rclcpp::QoS(10).best_effort();
    publisher_ = create_publisher<Odom>("/zav/lio/odometry", qos);
    if (raw_timestamps_)
      raw_publisher_ = create_publisher<Odom>("/zav/lio/odometry_raw_time", qos);
    correction_sub_ = create_subscription<Odom>(
        raw_timestamps_ ? "/super_lio/odom_raw_time" : "/super_lio/odom", qos,
        [this](Odom::ConstSharedPtr message) { correction(*message); });
    odom_sub_ = create_subscription<Odom>(
        raw_timestamps_ ? "/super_lio/imu/odom_raw_time" : "/super_lio/imu/odom", qos,
        [this](Odom::UniquePtr message) { odometry(std::move(message)); });
    RCLCPP_INFO(get_logger(), "Super-LIO -> /zav/lio/odometry; measurement stamps preserved");
  }

private:
  int64_t measurementClock() const {
    return raw_timestamps_ ? rawClockNs() : zav_super::steady_ns();
  }

  bool recent(int64_t age) const { return age >= 0 && age <= max_age_ns_; }

  void report(const char *reason) {
    if (reason == last_reason_) return;
    last_reason_ = reason;
    RCLCPP_INFO(get_logger(), "%s", reason);
  }

  void correction(const Odom &message) {
    if (validate(message)) return;
    const auto stamp = stamp_ns(message.header.stamp);
    const auto received = measurementClock();
    if ((raw_timestamps_ && !recent(received - stamp)) ||
        (has_correction_ && stamp <= correction_stamp_)) return;
    correction_stamp_ = stamp;
    correction_received_ = received;
    has_correction_ = true;
  }

  void odometry(Odom::UniquePtr message) {
    if (count_publishers(publisher_->get_topic_name()) != 1 ||
        count_publishers(odom_sub_->get_topic_name()) != 1 ||
        count_publishers(correction_sub_->get_topic_name()) != 1) {
      report("BLOCKED: duplicate or undiscovered odometry publisher; run only one estimator");
      return;
    }
    const auto stamp = stamp_ns(message->header.stamp);
    const auto received = measurementClock();
    if (raw_timestamps_ && !recent(received - stamp)) {
      report("BLOCKED: invalid raw measurement time");
      return;
    }
    if (stamp <= last_output_ || !has_correction_ || !recent(stamp - correction_stamp_) ||
        !recent(received - correction_received_)) {
      report("BLOCKED: waiting for recent LiDAR correction or monotonic IMU sample");
      return;
    }
    if (const char *reason = validate(*message)) {
      report(reason);
      return;
    }

    auto &q = message->pose.pose.orientation;
    const double quaternion[]{q.w, q.x, q.y, q.z};
    const double norm = std::sqrt(zav_lio_quat_norm_sq(quaternion));
    q.w /= norm;
    q.x /= norm;
    q.y /= norm;
    q.z /= norm;
    const double inverse[]{q.w, -q.x, -q.y, -q.z};
    auto &linear = message->twist.twist.linear;
    const double world_velocity[]{linear.x, linear.y, linear.z};
    double imu_velocity[3];
    zav_lio_rotate(inverse, world_velocity, imu_velocity);
    linear.x = imu_velocity[0];
    linear.y = imu_velocity[1];
    linear.z = imu_velocity[2];
    message->header.frame_id = "camera_init";
    message->child_frame_id = "mid360_imu";
    last_output_ = stamp;
    if (raw_publisher_) {
      raw_publisher_->publish(*message);
      const auto wall_now = now().nanoseconds();
      message->header.stamp = rclcpp::Time(wall_now - (rawClockNs() - stamp));
    }
    publisher_->publish(std::move(message));
    report("READY: forwarding Super-LIO IMU odometry with recent LiDAR correction");
  }

  bool raw_timestamps_ = false;
  bool has_correction_ = false;
  int64_t max_age_ns_ = 0;
  int64_t correction_stamp_ = 0;
  int64_t correction_received_ = 0;
  int64_t last_output_ = 0;
  std::string_view last_reason_;
  rclcpp::Publisher<Odom>::SharedPtr publisher_, raw_publisher_;
  rclcpp::Subscription<Odom>::SharedPtr correction_sub_, odom_sub_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<LioAdapter>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("super_lio_ev_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
