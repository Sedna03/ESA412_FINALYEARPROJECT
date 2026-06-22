#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace
{
struct ScanQuality
{
  size_t total{0};
  size_t valid{0};
  size_t near{0};
};

double finite_or(double value, double fallback)
{
  return std::isfinite(value) ? value : fallback;
}

double yaw_from_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & q = odom.pose.pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

class ScanDeskewNode : public rclcpp::Node
{
public:
  ScanDeskewNode()
  : Node("scan_deskew_node")
  {
    input_scan_topic_ = declare_parameter<std::string>("input_scan_topic", "/scan_raw");
    output_scan_topic_ = declare_parameter<std::string>("output_scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    enabled_ = declare_parameter<bool>("enabled", true);
    max_odom_age_sec_ = declare_parameter<double>("max_odom_age_sec", 0.5);
    max_imu_age_sec_ = declare_parameter<double>("max_imu_age_sec", 0.25);
    max_correction_rad_ = declare_parameter<double>("max_correction_rad", 0.8);
    use_twist_angular_velocity_ = declare_parameter<bool>("use_twist_angular_velocity", true);
    use_imu_angular_velocity_ = declare_parameter<bool>("use_imu_angular_velocity", true);
    imu_weight_ = declare_parameter<double>("imu_weight", 0.7);
    imu_angular_z_sign_ = declare_parameter<double>("imu_angular_z_sign", 1.0);
    imu_angular_z_bias_ = declare_parameter<double>("imu_angular_z_bias", 0.0);
    max_imu_angular_z_rad_s_ = declare_parameter<double>("max_imu_angular_z_rad_s", 5.0);
    fallback_scan_time_sec_ = declare_parameter<double>("fallback_scan_time_sec", 0.1);
    reference_time_ = declare_parameter<std::string>("reference_time", "middle");
    quality_filter_enabled_ = declare_parameter<bool>("quality_filter_enabled", true);
    min_valid_points_ = declare_parameter<int>("min_valid_points", 60);
    max_valid_count_jump_ratio_ = declare_parameter<double>("max_valid_count_jump_ratio", 2.5);
    near_range_m_ = declare_parameter<double>("near_range_m", 0.12);
    max_near_ratio_ = declare_parameter<double>("max_near_ratio", 0.35);

    imu_weight_ = std::clamp(imu_weight_, 0.0, 1.0);

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      output_scan_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      input_scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ScanDeskewNode::scan_callback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20,
      std::bind(&ScanDeskewNode::odom_callback, this, std::placeholders::_1));

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ScanDeskewNode::imu_callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "Scan deskew configured: %s -> %s using %s + %s, imu_weight=%.2f (%s)",
      input_scan_topic_.c_str(),
      output_scan_topic_.c_str(),
      odom_topic_.c_str(),
      imu_topic_.c_str(),
      imu_weight_,
      enabled_ ? "enabled" : "pass-through");
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);

    double estimated_angular_z = std::numeric_limits<double>::quiet_NaN();
    if (latest_odom_) {
      const double dt = (rclcpp::Time(msg->header.stamp) -
        rclcpp::Time(latest_odom_->header.stamp)).seconds();
      if (dt > 1.0e-4) {
        const double yaw_delta = std::atan2(
          std::sin(yaw_from_odom(*msg) - yaw_from_odom(*latest_odom_)),
          std::cos(yaw_from_odom(*msg) - yaw_from_odom(*latest_odom_)));
        estimated_angular_z = yaw_delta / dt;
      }
    }

    previous_odom_ = latest_odom_;
    latest_odom_ = msg;
    latest_pose_angular_z_ = estimated_angular_z;
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!use_imu_angular_velocity_) {
      return;
    }
    if (msg->angular_velocity_covariance[0] < 0.0) {
      return;
    }
    const double angular_z =
      imu_angular_z_sign_ * (msg->angular_velocity.z - imu_angular_z_bias_);
    if (!std::isfinite(angular_z)) {
      return;
    }
    if (std::abs(angular_z) > max_imu_angular_z_rad_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring IMU gyro spike for deskew: %.3f rad/s", angular_z);
      return;
    }

    std::lock_guard<std::mutex> lock(imu_mutex_);
    latest_imu_ = msg;
    latest_imu_angular_z_ = angular_z;
  }

  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    if (!scan_quality_ok(*msg)) {
      return;
    }

    if (!enabled_) {
      scan_pub_->publish(*msg);
      return;
    }

    nav_msgs::msg::Odometry::SharedPtr odom;
    double pose_angular_z = std::numeric_limits<double>::quiet_NaN();
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
      odom = latest_odom_;
      pose_angular_z = latest_pose_angular_z_;
    }

    sensor_msgs::msg::Imu::SharedPtr imu;
    double imu_angular_z = std::numeric_limits<double>::quiet_NaN();
    {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      imu = latest_imu_;
      imu_angular_z = latest_imu_angular_z_;
    }

    if (msg->ranges.empty()) {
      scan_pub_->publish(*msg);
      return;
    }

    double angular_z = std::numeric_limits<double>::quiet_NaN();
    if (odom) {
      const double odom_age = std::abs(
        (rclcpp::Time(msg->header.stamp) - rclcpp::Time(odom->header.stamp)).seconds());
      if (odom_age <= max_odom_age_sec_) {
        if (use_twist_angular_velocity_) {
          angular_z = odom->twist.twist.angular.z;
        }
        angular_z = finite_or(angular_z, pose_angular_z);
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Ignoring stale odom for deskew: %.3f sec old", odom_age);
      }
    }

    if (use_imu_angular_velocity_ && imu && std::isfinite(imu_angular_z)) {
      const double imu_age = std::abs(
        (rclcpp::Time(msg->header.stamp) - rclcpp::Time(imu->header.stamp)).seconds());
      if (imu_age <= max_imu_age_sec_) {
        if (std::isfinite(angular_z)) {
          angular_z = (imu_weight_ * imu_angular_z) + ((1.0 - imu_weight_) * angular_z);
        } else {
          angular_z = imu_angular_z;
        }
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Ignoring stale IMU gyro for deskew: %.3f sec old", imu_age);
      }
    }

    if (!std::isfinite(angular_z) || std::abs(angular_z) < 1.0e-5) {
      scan_pub_->publish(*msg);
      return;
    }

    const double scan_time = scan_duration(*msg);
    const double time_increment = beam_time_increment(*msg, scan_time);
    const double reference_offset = reference_time_offset(*msg, scan_time);

    auto deskewed = *msg;
    deskewed.ranges.assign(msg->ranges.size(), std::numeric_limits<float>::infinity());
    if (!msg->intensities.empty()) {
      deskewed.intensities.assign(msg->ranges.size(), 0.0F);
    }

    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const float range = msg->ranges[i];
      if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) {
        continue;
      }

      const double beam_time = static_cast<double>(i) * time_increment;
      double correction = angular_z * (beam_time - reference_offset);
      correction = std::clamp(correction, -max_correction_rad_, max_correction_rad_);

      const double corrected_index = static_cast<double>(i) + correction / msg->angle_increment;
      const int target_index = static_cast<int>(std::llround(corrected_index));
      if (target_index < 0 || target_index >= static_cast<int>(deskewed.ranges.size())) {
        continue;
      }

      auto & target_range = deskewed.ranges[static_cast<size_t>(target_index)];
      if (!std::isfinite(target_range) || range < target_range) {
        target_range = range;
        if (!deskewed.intensities.empty()) {
          deskewed.intensities[static_cast<size_t>(target_index)] =
            msg->intensities.empty() ? 0.0F : msg->intensities[i];
        }
      }
    }

    scan_pub_->publish(deskewed);
  }

  bool scan_quality_ok(const sensor_msgs::msg::LaserScan & scan)
  {
    if (!quality_filter_enabled_) {
      return true;
    }

    ScanQuality quality;
    quality.total = scan.ranges.size();
    for (const float range : scan.ranges) {
      if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
        continue;
      }
      ++quality.valid;
      if (range <= near_range_m_) {
        ++quality.near;
      }
    }

    const auto drop = [&](const char * reason) {
      ++dropped_scan_count_;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Dropping noisy scan (%s): valid=%zu prev=%zu near=%zu drops=%zu",
        reason, quality.valid, last_good_valid_count_, quality.near, dropped_scan_count_);
      return false;
    };

    if (quality.valid < static_cast<size_t>(std::max(min_valid_points_, 1))) {
      return drop("too few valid points");
    }

    if (quality.valid > 0U &&
      static_cast<double>(quality.near) / static_cast<double>(quality.valid) > max_near_ratio_)
    {
      return drop("too many near points");
    }

    if (last_good_valid_count_ >= static_cast<size_t>(std::max(min_valid_points_, 1))) {
      const double ratio = static_cast<double>(quality.valid) /
        static_cast<double>(last_good_valid_count_);
      if (ratio > max_valid_count_jump_ratio_ || ratio < (1.0 / max_valid_count_jump_ratio_)) {
        return drop("valid point count jump");
      }
    }

    last_good_valid_count_ = quality.valid;
    return true;
  }

  double scan_duration(const sensor_msgs::msg::LaserScan & scan) const
  {
    if (std::isfinite(scan.scan_time) && scan.scan_time > 0.0F) {
      return scan.scan_time;
    }
    return std::max(0.001, fallback_scan_time_sec_);
  }

  double beam_time_increment(const sensor_msgs::msg::LaserScan & scan, double scan_time) const
  {
    if (std::isfinite(scan.time_increment) && scan.time_increment > 0.0F) {
      return scan.time_increment;
    }
    if (scan.ranges.size() <= 1) {
      return 0.0;
    }
    return scan_time / static_cast<double>(scan.ranges.size() - 1);
  }

  double reference_time_offset(const sensor_msgs::msg::LaserScan & scan, double scan_time) const
  {
    if (reference_time_ == "start") {
      return 0.0;
    }
    if (reference_time_ == "end") {
      return scan_time;
    }
    if (scan.ranges.size() <= 1) {
      return 0.0;
    }
    return 0.5 * scan_time;
  }

  std::string input_scan_topic_;
  std::string output_scan_topic_;
  std::string odom_topic_;
  std::string imu_topic_;
  bool enabled_;
  double max_odom_age_sec_;
  double max_imu_age_sec_;
  double max_correction_rad_;
  bool use_twist_angular_velocity_;
  bool use_imu_angular_velocity_;
  double imu_weight_;
  double imu_angular_z_sign_;
  double imu_angular_z_bias_;
  double max_imu_angular_z_rad_s_;
  double fallback_scan_time_sec_;
  std::string reference_time_;
  bool quality_filter_enabled_;
  int min_valid_points_;
  double max_valid_count_jump_ratio_;
  double near_range_m_;
  double max_near_ratio_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

  std::mutex odom_mutex_;
  nav_msgs::msg::Odometry::SharedPtr previous_odom_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  double latest_pose_angular_z_{std::numeric_limits<double>::quiet_NaN()};

  std::mutex imu_mutex_;
  sensor_msgs::msg::Imu::SharedPtr latest_imu_;
  double latest_imu_angular_z_{std::numeric_limits<double>::quiet_NaN()};

  size_t last_good_valid_count_{0};
  size_t dropped_scan_count_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanDeskewNode>());
  rclcpp::shutdown();
  return 0;
}
