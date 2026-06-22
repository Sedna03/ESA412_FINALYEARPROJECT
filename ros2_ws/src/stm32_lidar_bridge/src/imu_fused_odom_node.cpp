#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

double yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double normalize_yaw(double yaw)
{
  while (yaw > kPi) {
    yaw -= 2.0 * kPi;
  }
  while (yaw < -kPi) {
    yaw += 2.0 * kPi;
  }
  return yaw;
}

geometry_msgs::msg::Quaternion quat_from_yaw(double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);

  geometry_msgs::msg::Quaternion msg;
  msg.x = q.x();
  msg.y = q.y();
  msg.z = q.z();
  msg.w = q.w();
  return msg;
}
}  // namespace

class ImuFusedOdomNode : public rclcpp::Node
{
public:
  ImuFusedOdomNode()
  : Node("imu_fused_odom_node")
  {
    rf2o_odom_topic_ = declare_parameter<std::string>("rf2o_odom_topic", "/rf2o/odom");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
    odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom");
    imu_angular_z_sign_ = declare_parameter<double>("imu_angular_z_sign", 1.0);
    imu_angular_z_bias_ = declare_parameter<double>("imu_angular_z_bias", 0.0);
    max_imu_dt_sec_ = declare_parameter<double>("max_imu_dt_sec", 0.1);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    rf2o_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      rf2o_odom_topic_, 10,
      std::bind(&ImuFusedOdomNode::rf2o_callback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ImuFusedOdomNode::imu_callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Fusing RF2O %s + IMU %s -> %s",
      rf2o_odom_topic_.c_str(), imu_topic_.c_str(), odom_topic_.c_str());
  }

private:
  void rf2o_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = *msg;
    latest_odom_.header.frame_id = odom_frame_id_;
    latest_odom_.child_frame_id = base_frame_id_;
    fused_yaw_ = yaw_from_quat(msg->pose.pose.orientation);
    fused_angular_z_ = msg->twist.twist.angular.z;
    have_odom_ = true;
    last_imu_stamp_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    publish(latest_odom_.header.stamp);
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    if (!have_odom_ || !gyro_z_valid(*msg)) {
      return;
    }

    const auto stamp = msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0 ?
      now() : rclcpp::Time(msg->header.stamp, get_clock()->get_clock_type());
    const double angular_z =
      imu_angular_z_sign_ * (msg->angular_velocity.z - imu_angular_z_bias_);

    if (last_imu_stamp_.nanoseconds() != 0) {
      const double dt = (stamp - last_imu_stamp_).seconds();
      if (dt > 0.0 && dt <= max_imu_dt_sec_) {
        fused_yaw_ = normalize_yaw(fused_yaw_ + angular_z * dt);
      }
    }

    fused_angular_z_ = angular_z;
    last_imu_stamp_ = stamp;
    publish(stamp);
  }

  bool gyro_z_valid(const sensor_msgs::msg::Imu & msg) const
  {
    return msg.angular_velocity_covariance[0] >= 0.0 && std::isfinite(msg.angular_velocity.z);
  }

  void publish(const rclcpp::Time & stamp)
  {
    auto odom = latest_odom_;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_id_;
    odom.child_frame_id = base_frame_id_;
    odom.pose.pose.orientation = quat_from_yaw(fused_yaw_);
    odom.twist.twist.angular.z = fused_angular_z_;

    odom_pub_->publish(odom);

    if (!publish_tf_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = odom.header.stamp;
    tf.header.frame_id = odom_frame_id_;
    tf.child_frame_id = base_frame_id_;
    tf.transform.translation.x = odom.pose.pose.position.x;
    tf.transform.translation.y = odom.pose.pose.position.y;
    tf.transform.translation.z = odom.pose.pose.position.z;
    tf.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  std::string rf2o_odom_topic_;
  std::string imu_topic_;
  std::string odom_topic_;
  std::string base_frame_id_;
  std::string odom_frame_id_;
  bool publish_tf_;
  double imu_angular_z_sign_;
  double imu_angular_z_bias_;
  double max_imu_dt_sec_;

  bool have_odom_{false};
  double fused_yaw_{0.0};
  double fused_angular_z_{0.0};
  rclcpp::Time last_imu_stamp_;
  nav_msgs::msg::Odometry latest_odom_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr rf2o_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuFusedOdomNode>());
  rclcpp::shutdown();
  return 0;
}
