#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;

double yaw_from_quat(const geometry_msgs::msg::Quaternion &q)
{
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double distance2d(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b)
{
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}
}  // namespace

class SlamSupervisorNode : public rclcpp::Node
{
public:
  SlamSupervisorNode()
  : Node("slam_supervisor")
  {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    map_topic_ = declare_parameter<std::string>("map_topic", "/map");
    command_topic_ = declare_parameter<std::string>("command_topic", "/slam/command");
    status_topic_ = declare_parameter<std::string>("status_topic", "/slam/status");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/slam/pose");
    trajectory_topic_ = declare_parameter<std::string>("trajectory_topic", "/slam/trajectory");
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    enable_simple_explorer_ = declare_parameter<bool>("enable_simple_explorer", false);
    lost_timeout_sec_ = declare_parameter<double>("lost_timeout_sec", 1.0);
    obstacle_stop_m_ = declare_parameter<double>("obstacle_stop_m", 0.45);
    obstacle_clear_m_ = declare_parameter<double>("obstacle_clear_m", 0.70);
    explore_linear_mps_ = declare_parameter<double>("explore_linear_mps", 0.12);
    explore_angular_rps_ = declare_parameter<double>("explore_angular_rps", 0.55);
    trajectory_min_distance_m_ = declare_parameter<double>("trajectory_min_distance_m", 0.03);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::SharedPtr msg) { handle_scan(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20, [this](nav_msgs::msg::Odometry::SharedPtr msg) { handle_odom(*msg); });
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { handle_map(*msg); });
    command_sub_ = create_subscription<std_msgs::msg::String>(
      command_topic_, 10, [this](std_msgs::msg::String::SharedPtr msg) { handle_command(msg->data); });

    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pose_topic_, 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>(
      trajectory_topic_, rclcpp::QoS(1).transient_local().reliable());
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);

    status_timer_ = create_wall_timer(500ms, [this]() { publish_status(); });
    explorer_timer_ = create_wall_timer(100ms, [this]() { tick_explorer(); });
  }

private:
  void handle_scan(const sensor_msgs::msg::LaserScan &scan)
  {
    last_scan_ns_ = now().nanoseconds();
    front_min_m_ = range_min_in_window(scan, -25.0, 25.0);
    left_min_m_ = range_min_in_window(scan, 30.0, 100.0);
    right_min_m_ = range_min_in_window(scan, -100.0, -30.0);
  }

  void handle_odom(const nav_msgs::msg::Odometry &odom)
  {
    last_odom_ns_ = now().nanoseconds();

    geometry_msgs::msg::PoseStamped pose;
    pose.header = odom.header;
    pose.pose = odom.pose.pose;
    pose_pub_->publish(pose);

    if (path_.header.frame_id.empty()) {
      path_.header.frame_id = pose.header.frame_id;
    }
    path_.header.stamp = pose.header.stamp;
    if (path_.poses.empty() ||
      distance2d(path_.poses.back().pose.position, pose.pose.position) >= trajectory_min_distance_m_)
    {
      path_.poses.push_back(pose);
      if (path_.poses.size() > 2000U) {
        path_.poses.erase(path_.poses.begin(), path_.poses.begin() + 500);
      }
      path_pub_->publish(path_);
    }

    latest_pose_line_ = pose_line(odom);
  }

  void handle_map(const nav_msgs::msg::OccupancyGrid &map)
  {
    last_map_ns_ = now().nanoseconds();
    map_updates_ += 1U;
    map_cells_ = static_cast<uint64_t>(map.info.width) * static_cast<uint64_t>(map.info.height);
  }

  void handle_command(std::string command)
  {
    std::transform(command.begin(), command.end(), command.begin(), [](unsigned char c) {
      return static_cast<char>(std::toupper(c));
    });
    if (command.rfind("SLAM_", 0) == 0) {
      command.erase(0, 5);
    }

    if (command == "START" || command == "EXPLORE") {
      if (estop_) {
        publish_ack("START rejected: emergency stop is latched");
        return;
      }
      exploring_ = enable_simple_explorer_;
      paused_ = false;
      publish_ack(exploring_ ? "START simple_explorer" : "START tracking_only");
    } else if (command == "PAUSE") {
      paused_ = true;
      exploring_ = false;
      publish_zero();
      publish_ack("PAUSE");
    } else if (command == "STOP") {
      paused_ = false;
      exploring_ = false;
      publish_zero();
      publish_ack("STOP");
    } else if (command == "E_STOP" || command == "ESTOP" || command == "EMERGENCY_STOP") {
      estop_ = true;
      exploring_ = false;
      publish_zero();
      publish_ack("E_STOP latched");
    } else if (command == "RESET_ESTOP") {
      estop_ = false;
      publish_ack("RESET_ESTOP");
    } else if (command == "RESET_MAP") {
      path_.poses.clear();
      path_pub_->publish(path_);
      publish_ack("RESET_MAP clears local trajectory; call slam_toolbox reset for graph/map reset");
    } else if (command == "SAVE_MAP") {
      publish_ack("SAVE_MAP requested; use slam_toolbox/map_saver service for ROS map files");
    } else {
      publish_ack("unknown command: " + command);
    }
  }

  void tick_explorer()
  {
    if (!enable_simple_explorer_ || !exploring_ || paused_ || estop_) {
      return;
    }

    geometry_msgs::msg::Twist cmd;
    if (!std::isfinite(front_min_m_) || front_min_m_ < obstacle_stop_m_) {
      cmd.angular.z = choose_turn_direction();
    } else {
      cmd.linear.x = explore_linear_mps_;
      if (std::isfinite(front_min_m_) && front_min_m_ < obstacle_clear_m_) {
        cmd.angular.z = 0.5 * choose_turn_direction();
      }
    }
    cmd_vel_pub_->publish(cmd);
  }

  double choose_turn_direction() const
  {
    if (std::isfinite(left_min_m_) && std::isfinite(right_min_m_)) {
      return left_min_m_ > right_min_m_ ? explore_angular_rps_ : -explore_angular_rps_;
    }
    return explore_angular_rps_;
  }

  double range_min_in_window(const sensor_msgs::msg::LaserScan &scan, double min_deg, double max_deg)
  {
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double angle_deg = (scan.angle_min + static_cast<double>(i) * scan.angle_increment) * 180.0 / kPi;
      if (angle_deg < min_deg || angle_deg > max_deg) {
        continue;
      }
      const float r = scan.ranges[i];
      if (std::isfinite(r) && r >= scan.range_min && r <= scan.range_max) {
        best = std::min(best, static_cast<double>(r));
      }
    }
    return best;
  }

  bool fresh(int64_t stamp_ns)
  {
    return stamp_ns != 0 && (static_cast<double>(now().nanoseconds() - stamp_ns) / 1.0e9) <= lost_timeout_sec_;
  }

  std::string tracking_state()
  {
    if (!fresh(last_scan_ns_)) {
      return "LOST_NO_SCAN";
    }
    if (!fresh(last_odom_ns_)) {
      return "LOST_NO_ODOM";
    }
    return "TRACKING";
  }

  std::string mode() const
  {
    if (estop_) {
      return "E_STOP";
    }
    if (paused_) {
      return "PAUSED";
    }
    if (exploring_) {
      return "EXPLORING";
    }
    return "MANUAL";
  }

  std::string pose_line(const nav_msgs::msg::Odometry &odom) const
  {
    std::ostringstream out;
    out << "SLAM_POSE," << odom.header.stamp.sec << "."
        << odom.header.stamp.nanosec << ","
        << odom.pose.pose.position.x << ","
        << odom.pose.pose.position.y << ","
        << yaw_from_quat(odom.pose.pose.orientation) * 180.0 / kPi << ",RF2O";
    return out.str();
  }

  void publish_status()
  {
    std_msgs::msg::String msg;
    std::ostringstream out;
    out << "SLAM_STATUS," << tracking_state()
        << ",mode=" << mode()
        << ",loop=SLAM_TOOLBOX"
        << ",map_updates=" << map_updates_
        << ",map_cells=" << map_cells_
        << ",front_m=" << front_min_m_;
    if (!latest_pose_line_.empty()) {
      out << "\n" << latest_pose_line_;
    }
    msg.data = out.str();
    status_pub_->publish(msg);
  }

  void publish_ack(const std::string &text)
  {
    std_msgs::msg::String msg;
    msg.data = "SLAM_ACK," + text;
    status_pub_->publish(msg);
  }

  void publish_zero()
  {
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
  }

  std::string scan_topic_;
  std::string odom_topic_;
  std::string map_topic_;
  std::string command_topic_;
  std::string status_topic_;
  std::string pose_topic_;
  std::string trajectory_topic_;
  std::string cmd_vel_topic_;

  bool enable_simple_explorer_{false};
  bool exploring_{false};
  bool paused_{false};
  bool estop_{false};
  double lost_timeout_sec_{1.0};
  double obstacle_stop_m_{0.45};
  double obstacle_clear_m_{0.70};
  double explore_linear_mps_{0.12};
  double explore_angular_rps_{0.55};
  double trajectory_min_distance_m_{0.03};

  double front_min_m_{std::numeric_limits<double>::infinity()};
  double left_min_m_{std::numeric_limits<double>::infinity()};
  double right_min_m_{std::numeric_limits<double>::infinity()};
  uint64_t map_updates_{0};
  uint64_t map_cells_{0};
  std::string latest_pose_line_;
  int64_t last_scan_ns_{0};
  int64_t last_odom_ns_{0};
  int64_t last_map_ns_{0};
  nav_msgs::msg::Path path_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr explorer_timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlamSupervisorNode>());
  rclcpp::shutdown();
  return 0;
}
