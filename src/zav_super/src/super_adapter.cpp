#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "zav_super/direct_super_lio.h"

namespace {
using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;
constexpr int64_t odom_max_age = 250000000;
constexpr int64_t cloud_max_age = 500000000;
constexpr int64_t future_tolerance = 20000000;

int64_t stampNs(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

bool fresh(int64_t stamp, int64_t now, int64_t limit) {
  const auto age = now - stamp;
  return age >= -future_tolerance && age < limit;
}

bool xyzLayout(const Cloud &message) {
  const Field *x = nullptr, *y = nullptr, *z = nullptr;
  for (const auto &field : message.fields) {
    if (field.name == "x") x = &field;
    else if (field.name == "y") y = &field;
    else if (field.name == "z") z = &field;
  }
  const auto fits = [&message](const Field *field) {
    return field && field->datatype == Field::FLOAT32 && field->offset <= message.point_step &&
           message.point_step - field->offset >= sizeof(float);
  };
  return fits(x) && fits(y) && fits(z) &&
         message.row_step >= uint64_t(message.width) * message.point_step &&
         message.data.size() >= uint64_t(message.row_step) * message.height;
}

class SuperAdapter final : public rclcpp::Node {
public:
  SuperAdapter() : Node("zav_super_adapter") {
    if (get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("Hardware requires use_sim_time=false");
    }
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/zav/lio/odometry");
    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "/super_lio/cloud_world");
    cloud_frame_ = declare_parameter<std::string>("cloud_frame", "world");
    odom_parent_ = declare_parameter<std::string>("odom_parent", "");
    odom_child_ = declare_parameter<std::string>("odom_child", "");
    const auto rotation = declare_parameter("body_from_imu_q_wxyz", std::vector<double>{});
    const auto offset = declare_parameter("imu_position_body_flu_m", std::vector<double>{});
    if (odom_parent_.empty() || odom_child_.empty() || rotation.size() != 4 || offset.size() != 3 ||
        !zav_lio_mount_init(rotation.data(), offset.data(), &mount_)) {
      throw std::invalid_argument("Invalid SUPER adapter frames or IMU mount");
    }
    odom_pub_ = create_publisher<Odom>("/argo/super/odom", 10);
    cloud_pub_ = create_publisher<Cloud>("/argo/super/cloud_world", 1);
    odom_sub_ = create_subscription<Odom>(odom_topic, rclcpp::SensorDataQoS(),
        [this](Odom::ConstSharedPtr message) { odometry(*message); });
    cloud_sub_ = create_subscription<Cloud>(cloud_topic, rclcpp::SensorDataQoS(),
        [this](Cloud::UniquePtr message) { cloud(std::move(message)); });
  }

private:
  void odometry(const Odom &message) {
    const auto stamp = stampNs(message.header.stamp);
    if (stamp <= last_stamp_ || !fresh(stamp, now().nanoseconds(), odom_max_age) ||
        count_publishers(odom_sub_->get_topic_name()) != 1) return;
    if (message.header.frame_id != odom_parent_ || message.child_frame_id != odom_child_) {
      RCLCPP_ERROR(get_logger(), "Unexpected IMU odometry frame");
      return;
    }

    const auto &p = message.pose.pose.position;
    const auto &q = message.pose.pose.orientation;
    const auto &v = message.twist.twist.linear;
    const auto &w = message.twist.twist.angular;
    ZavLioOdom imu{{p.x, p.y, p.z}, {q.w, q.x, q.y, q.z}, {v.x, v.y, v.z}, {w.x, w.y, w.z}};
    if (!zav_lio_valid_odom(&imu)) {
      RCLCPP_ERROR(get_logger(), "Invalid IMU odometry");
      return;
    }

    // The EV-format input expresses velocity in the IMU frame. The shared
    // body-state conversion expects velocity in the gravity-aligned world.
    double unit[4], world_velocity[3];
    zav_lio_unit_quat(imu.orientation, zav_lio_quat_norm_sq(imu.orientation), unit);
    zav_lio_rotate(unit, imu.velocity, world_velocity);
    for (int axis = 0; axis < 3; ++axis) imu.velocity[axis] = world_velocity[axis];
    ZavLioOdom body{};
    if (!zav_lio_body_state(&imu, &mount_, &body)) return;

    Odom output;
    output.header = message.header;
    output.header.frame_id = "world";
    output.child_frame_id = "argo_body";
    auto &position = output.pose.pose.position;
    auto &orientation = output.pose.pose.orientation;
    auto &linear = output.twist.twist.linear;
    auto &angular = output.twist.twist.angular;
    position.x = body.position[0]; position.y = body.position[1]; position.z = body.position[2];
    orientation.w = body.orientation[0]; orientation.x = body.orientation[1];
    orientation.y = body.orientation[2]; orientation.z = body.orientation[3];
    linear.x = body.velocity[0]; linear.y = body.velocity[1]; linear.z = body.velocity[2];
    angular.x = body.angular_velocity[0]; angular.y = body.angular_velocity[1]; angular.z = body.angular_velocity[2];
    // The IMU-coordinate covariance is not valid in the output frame.
    output.pose.covariance.fill(0.);
    output.twist.covariance.fill(0.);
    last_stamp_ = stamp;
    last_odom_rx_ = now().nanoseconds();
    odom_pub_->publish(output);
  }

  void cloud(Cloud::UniquePtr message) {
    const auto received = now().nanoseconds();
    if (!fresh(stampNs(message->header.stamp), received, cloud_max_age) ||
        message->header.frame_id != cloud_frame_ || message->width == 0 || message->height == 0 ||
        !last_odom_rx_ || received - *last_odom_rx_ > odom_max_age || !xyzLayout(*message)) return;
    message->header.frame_id = "world";
    cloud_pub_->publish(std::move(message));
  }

  std::string odom_parent_, odom_child_, cloud_frame_;
  ZavLioMount mount_{};
  int64_t last_stamp_ = 0;
  std::optional<int64_t> last_odom_rx_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SuperAdapter>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("zav_super_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
