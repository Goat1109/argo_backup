#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <json/json.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/string.hpp>

#include "zav_super/adapter_time.hpp"

namespace {
using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Field = sensor_msgs::msg::PointField;
using Status = std_msgs::msg::String;
using zav_super::stamp_ns;
using zav_super::steady_ns;
using namespace std::chrono_literals;
constexpr int64_t odom_max_age = 250000000;

struct Frame {
  double c, s, c_half, s_half;
  std::array<double, 3> t;
};

void rotateYaw(geometry_msgs::msg::Quaternion &q, double c, double s) {
  const auto w = q.w, x = q.x, y = q.y, z = q.z;
  q.w = c * w - 0. * x - 0. * y - s * z;
  q.x = c * x + 0. * w + 0. * z - s * y;
  q.y = c * y - 0. * z + 0. * w + s * x;
  q.z = c * z + 0. * y - 0. * x + s * w;
}

template<bool big>
float readFloat(const uint8_t *bytes) {
  uint32_t bits = 0;
  for (int i = 0; i < 4; ++i) bits |= uint32_t(bytes[big ? 3 - i : i]) << (8 * i);
  float value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

template<bool big>
void writeFloat(uint8_t *bytes, float value) {
  uint32_t bits;
  std::memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 4; ++i) bytes[big ? 3 - i : i] = uint8_t(bits >> (8 * i));
}

std::optional<std::array<uint32_t, 3>> xyzOffsets(const Cloud &cloud) {
  if (cloud.width == 0 || cloud.height == 0 ||
      cloud.row_step < uint64_t(cloud.width) * cloud.point_step ||
      cloud.data.size() < uint64_t(cloud.row_step) * cloud.height) return {};
  std::array<const Field *, 3> fields{};
  for (const auto &field : cloud.fields) {
    if (field.name == "x") fields[0] = &field;
    else if (field.name == "y") fields[1] = &field;
    else if (field.name == "z") fields[2] = &field;
  }
  std::array<uint32_t, 3> offsets;
  for (size_t i = 0; i < fields.size(); ++i) {
    const auto *field = fields[i];
    if (!field || field->datatype != Field::FLOAT32 || field->count != 1 ||
        field->offset > cloud.point_step || cloud.point_step - field->offset < sizeof(float)) return {};
    offsets[i] = field->offset;
  }
  return offsets;
}

template<bool big>
void transformCloud(Cloud &cloud, const Frame &frame, const std::array<uint32_t, 3> &offsets) {
  // Match the float32 arithmetic of the original NumPy implementation.
  const float c = float(frame.c), s = float(frame.s);
  const float tx = float(frame.t[0]), ty = float(frame.t[1]), tz = float(frame.t[2]);
  for (uint32_t row = 0; row < cloud.height; ++row) {
    auto *point = cloud.data.data() + size_t(row) * cloud.row_step;
    for (uint32_t column = 0; column < cloud.width; ++column, point += cloud.point_step) {
      const float x = readFloat<big>(point + offsets[0]);
      const float y = readFloat<big>(point + offsets[1]);
      writeFloat<big>(point + offsets[0], c * x - s * y + tx);
      writeFloat<big>(point + offsets[1], s * x + c * y + ty);
      // If fields overlap, update Z after X and Y as the Python adapter does.
      auto *z = point + offsets[2];
      writeFloat<big>(z, readFloat<big>(z) + tz);
    }
  }
}

class EpicFrameAdapter final : public rclcpp::Node {
public:
  EpicFrameAdapter() : Node("epic_profile_frame") {
    if (get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("Hardware frame requires wall time");
    const auto reference = declare_parameter("reference_position", std::vector<double>{0., 0., 0.});
    const auto yaw = declare_parameter("reference_yaw_deg", 0.);
    if (reference.size() != 3 || !std::isfinite(reference[0]) || !std::isfinite(reference[1]) ||
        !std::isfinite(reference[2]) || !std::isfinite(yaw))
      throw std::invalid_argument("Invalid EPIC frame anchor");
    reference_ = {reference[0], reference[1], reference[2]};
    reference_yaw_ = yaw * (std::acos(-1.) / 180.);
    Json::CharReaderBuilder builder;
    Json::CharReaderBuilder::strictMode(&builder.settings_);
    json_.reset(builder.newCharReader());

    const auto latest_frame = rclcpp::QoS(1).reliable().transient_local();
    const auto sensors = rclcpp::SensorDataQoS();
    odom_pub_ = create_publisher<Odom>("/epic/profile_odom", sensors);
    cloud_pub_ = create_publisher<Cloud>("/epic/profile_cloud", sensors);
    path_pub_ = create_publisher<Path>("/mission/exploration_path", 1);
    frame_pub_ = create_publisher<Pose>("/zav/epic/profile_transform", latest_frame);
    bridge_sub_ = create_subscription<Status>("/zav_real/status", latest_frame,
        [this](Status::ConstSharedPtr message) { bridge(*message); });
    odom_sub_ = create_subscription<Odom>("/argo/super/odom", sensors,
        [this](Odom::UniquePtr message) { odometry(std::move(message)); });
    cloud_sub_ = create_subscription<Cloud>("/argo/super/cloud_world", sensors,
        [this](Cloud::UniquePtr message) { cloud(std::move(message)); });
    path_sub_ = create_subscription<Path>("/epic/profile_path", 1,
        [this](Path::UniquePtr message) { path(std::move(message)); });
    timer_ = create_wall_timer(100ms, [this] { publishFrame(); });
  }

private:
  bool fresh(int64_t stamp, int64_t limit) {
    const auto age = now().nanoseconds() - stamp;
    return age >= -20000000 && age < limit;
  }

  bool freshFrame() const {
    return frame_ && odom_received_ && steady_ns() - *odom_received_ <= odom_max_age;
  }

  void bridge(const Status &message) {
    Json::Value status;
    if (!json_->parse(message.data.data(), message.data.data() + message.data.size(), &status, nullptr) ||
        !status.isObject()) {
      ground_ = false;
      return;
    }
    const auto &checks = status["checks"];
    const bool ground = status["armed"] == Json::Value(false) &&
        status["landed_fresh"] == Json::Value(true) && status["landed"] == Json::Value(true) &&
        checks.isObject() && checks["heartbeat"] == Json::Value(true);
    const auto received = steady_ns();
    if (ground) {
      if (ground_) {
        ++ground_samples_;
      } else {
        ground_since_ = received;
        ground_samples_ = 1;
      }
    } else {
      ground_since_.reset();
      ground_samples_ = 0;
    }
    ground_ = ground;
    bridge_received_ = received;
  }

  void odometry(Odom::UniquePtr message) {
    const auto stamp = stamp_ns(message->header.stamp);
    if (message->header.frame_id != "world" || message->child_frame_id != "argo_body" ||
        !fresh(stamp, odom_max_age) || stamp <= last_odom_stamp_ ||
        count_publishers(odom_sub_->get_topic_name()) != 1) return;
    auto &p = message->pose.pose.position;
    auto &q = message->pose.pose.orientation;
    auto &v = message->twist.twist.linear;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) return;
    const double norm = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
    if (!(norm > .95 && norm < 1.05)) return;
    const auto received = steady_ns();
    if (!frame_) {
      if (!ground_ || ground_samples_ < 3 || !ground_since_ || received - *ground_since_ < 500000000 ||
          !bridge_received_ || received - *bridge_received_ > 600000000 ||
          std::hypot(v.x, v.y, v.z) >= .15) return;
      const double heading = std::atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
      const double yaw = reference_yaw_ - heading;
      const double c = std::cos(yaw), s = std::sin(yaw);
      frame_ = Frame{c, s, std::cos(yaw / 2), std::sin(yaw / 2),
          {reference_[0] - c*p.x + s*p.y, reference_[1] - s*p.x - c*p.y, reference_[2] - p.z}};
      RCLCPP_INFO(get_logger(), "EPIC profile aligned; ground world=[%.9f, %.9f, %.9f], heading=%.9f rad",
          p.x, p.y, p.z, heading);
    }
    odom_received_ = received;
    last_odom_stamp_ = stamp;
    if (odom_pub_->get_subscription_count() == 0) return;
    const auto &f = *frame_;
    const double x = p.x, y = p.y, vx = v.x, vy = v.y;
    p.x = f.c*x - f.s*y + f.t[0];
    p.y = f.s*x + f.c*y + f.t[1];
    p.z += f.t[2];
    rotateYaw(q, f.c_half, f.s_half);
    v.x = f.c*vx - f.s*vy;
    v.y = f.s*vx + f.c*vy;
    message->pose.covariance.fill(0.);
    message->twist.covariance.fill(0.);
    odom_pub_->publish(std::move(message));
  }

  void cloud(Cloud::UniquePtr message) {
    if (!freshFrame() || !fresh(stamp_ns(message->header.stamp), 500000000) ||
        message->header.frame_id != "world") return;
    const auto offsets = xyzOffsets(*message);
    if (!offsets) {
      RCLCPP_ERROR(get_logger(), "Invalid EPIC cloud layout or XYZ fields");
      return;
    }
    if (message->is_bigendian) transformCloud<true>(*message, *frame_, *offsets);
    else transformCloud<false>(*message, *frame_, *offsets);
    cloud_pub_->publish(std::move(message));
  }

  void path(Path::UniquePtr message) {
    if (!freshFrame() || !fresh(stamp_ns(message->header.stamp), 1000000000) ||
        message->header.frame_id != "world" || count_publishers(path_sub_->get_topic_name()) != 1) return;
    const auto &f = *frame_;
    for (auto &pose : message->poses) {
      auto &p = pose.pose.position;
      const double x = p.x - f.t[0], y = p.y - f.t[1];
      p.x = f.c*x + f.s*y;
      p.y = -f.s*x + f.c*y;
      p.z -= f.t[2];
      rotateYaw(pose.pose.orientation, f.c_half, -f.s_half);
    }
    path_pub_->publish(std::move(message));
  }

  void publishFrame() {
    if (!freshFrame()) return;
    Pose message;
    message.header.frame_id = "epic_profile";
    message.header.stamp = now();
    const auto &f = *frame_;
    message.pose.position.x = f.t[0];
    message.pose.position.y = f.t[1];
    message.pose.position.z = f.t[2];
    message.pose.orientation.w = f.c_half;
    message.pose.orientation.z = f.s_half;
    frame_pub_->publish(message);
  }

  std::array<double, 3> reference_{};
  double reference_yaw_ = 0.;
  std::optional<Frame> frame_;
  std::optional<int64_t> ground_since_, bridge_received_, odom_received_;
  int64_t last_odom_stamp_ = 0;
  uint64_t ground_samples_ = 0;
  bool ground_ = false;
  std::unique_ptr<Json::CharReader> json_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Publisher<Path>::SharedPtr path_pub_;
  rclcpp::Publisher<Pose>::SharedPtr frame_pub_;
  rclcpp::Subscription<Status>::SharedPtr bridge_sub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Path>::SharedPtr path_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<EpicFrameAdapter>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("epic_profile_frame"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
