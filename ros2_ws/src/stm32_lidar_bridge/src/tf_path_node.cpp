#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "rviz_2d_overlay_msgs/msg/overlay_text.hpp"

using namespace std::chrono_literals;

namespace
{
double distance2d(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}
}  // namespace

class TfPathNode : public rclcpp::Node
{
public:
  TfPathNode()
  : Node("tf_path_node"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    path_topic_ = declare_parameter<std::string>("path_topic", "/slam/trajectory");
    total_distance_overlay_topic_ = declare_parameter<std::string>(
      "total_distance_overlay_topic", "/total_distance_overlay");
    min_distance_m_ = declare_parameter<double>("min_distance_m", 0.03);
    max_distance_step_m_ = declare_parameter<double>("max_distance_step_m", 0.25);
    max_poses_ = declare_parameter<int>("max_poses", 2000);
    const double rate_hz = declare_parameter<double>("rate_hz", 10.0);

    path_.header.frame_id = map_frame_;
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(1).transient_local().reliable());
    total_distance_overlay_pub_ = create_publisher<rviz_2d_overlay_msgs::msg::OverlayText>(
      total_distance_overlay_topic_, rclcpp::QoS(1).transient_local().reliable());
    // ponytail: one Cartographer pose source avoids a competing odometry TF chain.
    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(rate_hz, 1.0))),
      [this]() { tick(); });
  }

private:
  void tick()
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }

    geometry_msgs::msg::PoseStamped pose;
    pose.header = tf.header;
    pose.pose.position.x = tf.transform.translation.x;
    pose.pose.position.y = tf.transform.translation.y;
    pose.pose.position.z = tf.transform.translation.z;
    pose.pose.orientation = tf.transform.rotation;
    track_distance(pose.pose.position);

    if (!path_.poses.empty() &&
      distance2d(path_.poses.back().pose.position, pose.pose.position) < min_distance_m_)
    {
      return;
    }

    path_.header.stamp = pose.header.stamp;
    path_.poses.push_back(pose);
    if (static_cast<int>(path_.poses.size()) > max_poses_) {
      path_.poses.erase(path_.poses.begin(), path_.poses.begin() + (max_poses_ / 4));
    }
    path_pub_->publish(path_);
  }

  void track_distance(const geometry_msgs::msg::Point & position)
  {
    if (!std::isfinite(position.x) || !std::isfinite(position.y)) {
      return;
    }
    if (have_last_map_position_) {
      const double delta_m = distance2d(last_map_position_, position);
      if (delta_m >= min_distance_m_) {
        if (delta_m <= max_distance_step_m_) {
          total_distance_m_ += delta_m;
        }
        // ponytail: discard map-correction jumps; raise max_distance_step_m for a faster robot.
        last_map_position_ = position;
        publish_total_distance_overlay();
      }
    } else {
      last_map_position_ = position;
      have_last_map_position_ = true;
      publish_total_distance_overlay();
    }
  }

  void publish_total_distance_overlay()
  {
    rviz_2d_overlay_msgs::msg::OverlayText overlay;
    overlay.action = overlay.ADD;
    overlay.width = 260;
    overlay.height = 38;
    overlay.horizontal_distance = 12;
    overlay.vertical_distance = 12;
    overlay.horizontal_alignment = overlay.RIGHT;
    overlay.vertical_alignment = overlay.TOP;
    overlay.bg_color.r = overlay.bg_color.g = overlay.bg_color.b = 0.05F;
    overlay.bg_color.a = 0.75F;
    overlay.line_width = 2;
    overlay.text_size = 16.0F;
    overlay.font = "DejaVu Sans";
    overlay.fg_color.r = overlay.fg_color.g = overlay.fg_color.b = overlay.fg_color.a = 1.0F;
    std::ostringstream text;
    text << std::fixed << std::setprecision(2) << "Total: " << total_distance_m_ << " m";
    overlay.text = text.str();
    total_distance_overlay_pub_->publish(overlay);
  }

  std::string map_frame_;
  std::string base_frame_;
  std::string path_topic_;
  std::string total_distance_overlay_topic_;
  double min_distance_m_;
  double max_distance_step_m_;
  int max_poses_;
  double total_distance_m_{0.0};
  geometry_msgs::msg::Point last_map_position_;
  bool have_last_map_position_{false};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  nav_msgs::msg::Path path_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<rviz_2d_overlay_msgs::msg::OverlayText>::SharedPtr total_distance_overlay_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    geometry_msgs::msg::Point start, finish;
    finish.x = 3.0;
    finish.y = 4.0;
    assert(distance2d(start, finish) == 5.0);
    return 0;
  }
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfPathNode>());
  rclcpp::shutdown();
  return 0;
}
