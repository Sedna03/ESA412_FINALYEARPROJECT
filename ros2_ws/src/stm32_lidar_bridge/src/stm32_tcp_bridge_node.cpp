#include <boost/asio.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

using boost::asio::ip::tcp;
using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;

uint16_t read_u16_le(const std::vector<uint8_t> &buf, size_t offset)
{
  return static_cast<uint16_t>(buf[offset]) |
         static_cast<uint16_t>(static_cast<uint16_t>(buf[offset + 1]) << 8U);
}

float read_f32_le(const std::vector<uint8_t> &buf, size_t offset)
{
  float value = 0.0F;
  std::array<uint8_t, 4> bytes{buf[offset], buf[offset + 1], buf[offset + 2], buf[offset + 3]};
  std::memcpy(&value, bytes.data(), sizeof(value));
  return value;
}

bool xor_checksum_ok(const std::vector<uint8_t> &packet)
{
  if (packet.size() < 3U) {
    return false;
  }
  uint8_t checksum = 0U;
  for (size_t i = 0; i + 1U < packet.size(); ++i) {
    checksum ^= packet[i];
  }
  return checksum == packet.back();
}

bool ydlidar_checksum_ok(const std::vector<uint8_t> &packet)
{
  if (packet.size() < 10U) {
    return false;
  }

  const uint8_t ct = packet[2];
  const uint8_t lsn = packet[3];
  const uint16_t fsa = read_u16_le(packet, 4);
  const uint16_t lsa = read_u16_le(packet, 6);
  const uint16_t received = read_u16_le(packet, 8);

  uint16_t checksum = read_u16_le(packet, 0);
  checksum ^= fsa;
  checksum ^= lsa;
  checksum ^= static_cast<uint16_t>((static_cast<uint16_t>(lsn) << 8U) | ct);

  for (uint8_t i = 0; i < lsn; ++i) {
    const size_t base = 10U + static_cast<size_t>(i) * 2U;
    checksum ^= read_u16_le(packet, base);
  }

  return checksum == received;
}

double deg_to_rad(double deg)
{
  return deg * kPi / 180.0;
}

double normalize_deg(double deg)
{
  double value = std::fmod(deg, 360.0);
  if (value < 0.0) {
    value += 360.0;
  }
  return value;
}

double normalize_signed_deg(double deg)
{
  double value = normalize_deg(deg);
  if (value >= 180.0) {
    value -= 360.0;
  }
  return value;
}

double signed_delta_deg(double from_deg, double to_deg)
{
  return normalize_signed_deg(to_deg - from_deg);
}

std::vector<std::string> split_csv(const std::string &line)
{
  std::vector<std::string> parts;
  std::stringstream stream(line);
  std::string item;
  while (std::getline(stream, item, ',')) {
    parts.push_back(item);
  }
  return parts;
}
}  // namespace

class STM32TcpBridgeNode : public rclcpp::Node
{
public:
  STM32TcpBridgeNode()
  : Node("stm32_tcp_bridge_node"),
    io_context_(),
    latest_ranges_(360, std::numeric_limits<float>::infinity()),
    latest_intensities_(360, 0.0F)
  {
    esp8266_ip_ = declare_parameter<std::string>("esp8266_ip", "192.168.0.200");
    esp8266_port_ = declare_parameter<int>("esp8266_port", 8080);
    reconnect_delay_ms_ = declare_parameter<int>("reconnect_delay_ms", 1000);
    scan_rate_hz_ = declare_parameter<int>("scan_rate_hz", 10);
    imu_rate_hz_ = declare_parameter<int>("imu_rate_hz", 100);
    frame_id_base_ = declare_parameter<std::string>("frame_id_base", "base_link");
    frame_id_scan_ = declare_parameter<std::string>("frame_id_scan", "laser");
    frame_id_imu_ = declare_parameter<std::string>("frame_id_imu", "imu_link");
    frame_id_odom_ = declare_parameter<std::string>("frame_id_odom", "odom");
    frame_id_map_ = declare_parameter<std::string>("frame_id_map", "map");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    laser_height_m_ = declare_parameter<double>("laser_height_m", 0.15);
    scan_bins_ = declare_parameter<int>("scan_bins", 360);
    scan_angle_min_deg_ = declare_parameter<double>("scan_angle_min_deg", -180.0);
    scan_angle_max_deg_ = declare_parameter<double>("scan_angle_max_deg", 180.0);
    scan_angle_offset_deg_ = declare_parameter<double>("scan_angle_offset_deg", 0.0);
    scan_angle_invert_ = declare_parameter<bool>("scan_angle_invert", true);
    scan_deskew_enabled_ = declare_parameter<bool>("scan_deskew_enabled", true);
    scan_deskew_max_correction_deg_ = declare_parameter<double>("scan_deskew_max_correction_deg", 45.0);
    range_min_m_ = declare_parameter<double>("range_min_m", 0.05);
    range_max_m_ = declare_parameter<double>("range_max_m", 7.0);
    scan_stale_timeout_sec_ = declare_parameter<double>("scan_stale_timeout_sec", 0.30);
    publish_static_tf_ = declare_parameter<bool>("publish_static_tf", true);
    publish_odom_tf_ = declare_parameter<bool>("publish_odom_tf", true);
    publish_firmware_odom_ = declare_parameter<bool>("publish_firmware_odom", true);
    firmware_odom_topic_ = declare_parameter<std::string>("firmware_odom_topic", "/odom");
    odom_yaw_sign_ = declare_parameter<double>("odom_yaw_sign", -1.0);
    odom_yaw_offset_deg_ = declare_parameter<double>("odom_yaw_offset_deg", 0.0);
    odom_tf_rate_hz_ = declare_parameter<int>("odom_tf_rate_hz", 30);
    forward_cmd_vel_ = declare_parameter<bool>("forward_cmd_vel", false);
    cmd_vel_prefix_ = declare_parameter<std::string>("cmd_vel_prefix", "CMD_VEL");

    scan_bins_ = std::max(90, std::min(scan_bins_, 1440));
    if (scan_angle_max_deg_ <= scan_angle_min_deg_) {
      RCLCPP_WARN(
        get_logger(),
        "Invalid scan angle limits %.2f..%.2f deg; using -180..180",
        scan_angle_min_deg_,
        scan_angle_max_deg_);
      scan_angle_min_deg_ = -180.0;
      scan_angle_max_deg_ = 180.0;
    }
    scan_angle_span_deg_ = scan_angle_max_deg_ - scan_angle_min_deg_;
    latest_ranges_.assign(static_cast<size_t>(scan_bins_), std::numeric_limits<float>::infinity());
    latest_intensities_.assign(static_cast<size_t>(scan_bins_), 0.0F);
    latest_range_stamp_ns_.assign(static_cast<size_t>(scan_bins_), 0);
    latest_range_yaw_deg_.assign(
      static_cast<size_t>(scan_bins_), std::numeric_limits<double>::quiet_NaN());

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
      scan_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile());
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::QoS(rclcpp::KeepLast(20)).best_effort().durability_volatile());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(firmware_odom_topic_, 10);
    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/occupancy_grid", rclcpp::QoS(1).transient_local().reliable());

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&STM32TcpBridgeNode::cmd_vel_callback, this, std::placeholders::_1));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    if (publish_static_tf_) {
      publish_static_transforms();
    }
    publish_odom(0.0, 0.0, 0.0);

    const auto scan_period = std::chrono::duration<double>(1.0 / std::max(scan_rate_hz_, 1));
    scan_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(scan_period),
      std::bind(&STM32TcpBridgeNode::publish_scan, this));

    const auto odom_tf_period = std::chrono::duration<double>(1.0 / std::max(odom_tf_rate_hz_, 1));
    odom_tf_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(odom_tf_period),
      std::bind(&STM32TcpBridgeNode::publish_latest_odom_tf, this));

    network_thread_ = std::thread([this]() { network_loop(); });
    RCLCPP_INFO(
      get_logger(),
      "STM32 TCP bridge configured for %s:%d, scan topic '%s', firmware odom topic '%s', odom TF %s",
      esp8266_ip_.c_str(),
      esp8266_port_,
      scan_topic_.c_str(),
      firmware_odom_topic_.c_str(),
      publish_odom_tf_ ? "enabled" : "disabled");
  }

  ~STM32TcpBridgeNode() override
  {
    stop_requested_.store(true);
    {
      std::lock_guard<std::mutex> lock(socket_mutex_);
      if (socket_) {
        boost::system::error_code ignored;
        socket_->close(ignored);
      }
    }
    io_context_.stop();
    if (network_thread_.joinable()) {
      network_thread_.join();
    }
  }

private:
  void publish_static_transforms()
  {
    const auto stamp = now();

    geometry_msgs::msg::TransformStamped laser_tf;
    laser_tf.header.stamp = stamp;
    laser_tf.header.frame_id = frame_id_base_;
    laser_tf.child_frame_id = frame_id_scan_;
    laser_tf.transform.translation.z = laser_height_m_;
    laser_tf.transform.rotation.w = 1.0;

    geometry_msgs::msg::TransformStamped imu_tf;
    imu_tf.header.stamp = stamp;
    imu_tf.header.frame_id = frame_id_base_;
    imu_tf.child_frame_id = frame_id_imu_;
    imu_tf.transform.translation.z = 0.05;
    imu_tf.transform.rotation.w = 1.0;

    static_tf_broadcaster_->sendTransform({laser_tf, imu_tf});
  }

  void network_loop()
  {
    while (rclcpp::ok() && !stop_requested_.load()) {
      try {
        io_context_.restart();
        tcp::resolver resolver(io_context_);
        auto endpoints = resolver.resolve(esp8266_ip_, std::to_string(esp8266_port_));

        auto socket = std::make_shared<tcp::socket>(io_context_);
        boost::asio::connect(*socket, endpoints);
        socket->set_option(tcp::no_delay(true));

        {
          std::lock_guard<std::mutex> lock(socket_mutex_);
          socket_ = std::move(socket);
        }

        RCLCPP_INFO(get_logger(), "Connected to ESP8266 TCP stream at %s:%d", esp8266_ip_.c_str(), esp8266_port_);
        std::array<uint8_t, 2048> buffer{};

        while (rclcpp::ok() && !stop_requested_.load()) {
          boost::system::error_code error;
          size_t count = 0U;
          std::shared_ptr<tcp::socket> active_socket;
          {
            std::lock_guard<std::mutex> lock(socket_mutex_);
            active_socket = socket_;
          }
          if (!active_socket) {
            break;
          }
          count = active_socket->read_some(boost::asio::buffer(buffer), error);

          if (error) {
            RCLCPP_WARN(get_logger(), "ESP8266 TCP read failed: %s", error.message().c_str());
            break;
          }

          if (count > 0U) {
            std::lock_guard<std::mutex> lock(parser_mutex_);
            rx_buffer_.insert(rx_buffer_.end(), buffer.begin(), buffer.begin() + static_cast<long>(count));
            parse_rx_buffer();
          }
        }
      } catch (const std::exception &ex) {
        RCLCPP_WARN(get_logger(), "ESP8266 TCP connection failed: %s", ex.what());
      }

      {
        std::lock_guard<std::mutex> lock(socket_mutex_);
        if (socket_) {
          boost::system::error_code ignored;
          socket_->close(ignored);
          socket_.reset();
        }
      }

      if (!stop_requested_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(std::max(reconnect_delay_ms_, 100)));
      }
    }
  }

  void parse_rx_buffer()
  {
    while (rx_buffer_.size() >= 1U) {
      if (rx_buffer_[0] == 0xAAU) {
        if (rx_buffer_.size() < 4U) {
          return;
        }
        if (rx_buffer_[1] != 0x55U) {
          consume_one_as_ascii();
          continue;
        }
        const uint8_t lsn = rx_buffer_[3];
        if (lsn == 0U || lsn > 64U) {
          rx_buffer_.erase(rx_buffer_.begin());
          ++parser_resync_count_;
          continue;
        }
        const size_t expected_len = 10U + static_cast<size_t>(lsn) * 2U;
        if (rx_buffer_.size() < expected_len) {
          return;
        }
        std::vector<uint8_t> packet(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<long>(expected_len));
        if (ydlidar_checksum_ok(packet)) {
          handle_lidar_packet(packet);
          rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<long>(expected_len));
        } else {
          rx_buffer_.erase(rx_buffer_.begin());
          ++checksum_error_count_;
          ++parser_resync_count_;
        }
      } else if (rx_buffer_[0] == 0xACU) {
        if (rx_buffer_.size() < 2U) {
          return;
        }
        const uint8_t marker = rx_buffer_[1];
        size_t expected_len = 0U;
        if (marker == 0x52U) {
          if (rx_buffer_.size() < 20U) {
            return;
          }
          const uint16_t traj_count = read_u16_le(rx_buffer_, 18);
          if (traj_count > 100U) {
            rx_buffer_.erase(rx_buffer_.begin());
            ++parser_resync_count_;
            continue;
          }
          expected_len = 20U + static_cast<size_t>(traj_count) * 8U + 1U;
        } else if (marker == 0x5DU || marker == 0x5EU) {
          if (rx_buffer_.size() < 6U) {
            return;
          }
          const uint16_t width = read_u16_le(rx_buffer_, 2);
          const uint16_t height = read_u16_le(rx_buffer_, 4);
          if (width == 0U || height == 0U || width > 400U || height > 400U) {
            rx_buffer_.erase(rx_buffer_.begin());
            ++parser_resync_count_;
            continue;
          }
          expected_len = 18U + static_cast<size_t>(width) * static_cast<size_t>(height) + 1U;
        } else if (marker == 0x5FU) {
          if (rx_buffer_.size() < 8U) {
            return;
          }
          const uint16_t cell_count = read_u16_le(rx_buffer_, 6);
          if (cell_count == 0U || cell_count > 1000U) {
            rx_buffer_.erase(rx_buffer_.begin());
            ++parser_resync_count_;
            continue;
          }
          expected_len = 8U + static_cast<size_t>(cell_count) * 3U + 1U;
        } else {
          rx_buffer_.erase(rx_buffer_.begin());
          ++parser_resync_count_;
          continue;
        }

        if (rx_buffer_.size() < expected_len) {
          return;
        }
        std::vector<uint8_t> packet(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<long>(expected_len));
        if (xor_checksum_ok(packet)) {
          if (marker == 0x52U) {
            handle_robot_state_packet(packet);
          } else if (marker == 0x5DU || marker == 0x5EU) {
            handle_grid_packet(packet);
          } else if (marker == 0x5FU) {
            handle_grid_delta_packet(packet);
          }
          rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + static_cast<long>(expected_len));
        } else {
          rx_buffer_.erase(rx_buffer_.begin());
          ++checksum_error_count_;
          ++parser_resync_count_;
        }
      } else {
        consume_one_as_ascii();
      }
    }
  }

  void consume_one_as_ascii()
  {
    const uint8_t byte = rx_buffer_[0];
    rx_buffer_.erase(rx_buffer_.begin());
    if (byte == '\n') {
      if (!ascii_line_.empty()) {
        handle_ascii_line(ascii_line_);
        ascii_line_.clear();
      }
    } else if (byte != '\r') {
      if (ascii_line_.size() < 256U) {
        ascii_line_.push_back(static_cast<char>(byte));
      } else {
        ascii_line_.clear();
      }
    }
  }

  void handle_lidar_packet(const std::vector<uint8_t> &packet)
  {
    const uint8_t ct = packet[2];
    const uint8_t lsn = packet[3];
    const bool is_zero_packet = (ct & 0x01U) != 0U;
    if (is_zero_packet) {
      return;
    }

    const double start_deg = static_cast<double>(read_u16_le(packet, 4) >> 1U) / 64.0;
    const double end_deg = static_cast<double>(read_u16_le(packet, 6) >> 1U) / 64.0;
    if (start_deg < 0.0 || start_deg >= 360.0 || end_deg < 0.0 || end_deg >= 360.0) {
      return;
    }

    double span = end_deg - start_deg;
    if (span < 0.0) {
      span += 360.0;
    }
    if (span <= 0.0 || span > 90.0) {
      return;
    }

    std::lock_guard<std::mutex> lock(scan_mutex_);
    const int64_t stamp_ns = now().nanoseconds();
    for (uint8_t i = 0; i < lsn; ++i) {
      const double ratio = (lsn <= 1U) ? 0.0 : static_cast<double>(i) / static_cast<double>(lsn - 1U);
      const double angle_deg = normalize_deg(start_deg + span * ratio);
      const double oriented_angle_deg = scan_angle_invert_ ? -angle_deg : angle_deg;
      const double scan_angle_deg = normalize_signed_deg(oriented_angle_deg + scan_angle_offset_deg_);
      const uint16_t raw_distance = read_u16_le(packet, 10U + static_cast<size_t>(i) * 2U);
      const double distance_m = (static_cast<double>(raw_distance) / 4.0) / 1000.0;
      if (distance_m < range_min_m_ || distance_m > range_max_m_) {
        continue;
      }
      if (scan_angle_deg < scan_angle_min_deg_ || scan_angle_deg >= scan_angle_max_deg_) {
        continue;
      }
      const double angle_fraction = (scan_angle_deg - scan_angle_min_deg_) / scan_angle_span_deg_;
      const int bin = std::max(
        0,
        std::min(
          scan_bins_ - 1,
          static_cast<int>(std::floor(angle_fraction * static_cast<double>(scan_bins_)))));
      latest_ranges_[static_cast<size_t>(bin)] = static_cast<float>(distance_m);
      latest_intensities_[static_cast<size_t>(bin)] = 1.0F;
      latest_range_stamp_ns_[static_cast<size_t>(bin)] = stamp_ns;
      latest_range_yaw_deg_[static_cast<size_t>(bin)] = current_odom_yaw_deg_;
      has_scan_data_ = true;
    }
  }

  void publish_scan()
  {
    std::vector<float> ranges;
    std::vector<float> intensities;
    std::vector<int64_t> range_stamps;
    std::vector<double> range_yaws;
    double reference_yaw_deg = std::numeric_limits<double>::quiet_NaN();
    bool have_reference_yaw = false;
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      if (!has_scan_data_) {
        return;
      }
      ranges = latest_ranges_;
      intensities = latest_intensities_;
      range_stamps = latest_range_stamp_ns_;
      range_yaws = latest_range_yaw_deg_;
      reference_yaw_deg = current_odom_yaw_deg_;
      have_reference_yaw = odom_yaw_valid_ && std::isfinite(reference_yaw_deg);
      const int64_t stamp_ns = now().nanoseconds();
      const int64_t stale_timeout_ns = static_cast<int64_t>(scan_stale_timeout_sec_ * 1.0e9);
      bool still_have_recent_data = false;
      for (size_t i = 0; i < ranges.size(); ++i) {
        if (range_stamps[i] == 0 || (stamp_ns - range_stamps[i]) > stale_timeout_ns) {
          ranges[i] = std::numeric_limits<float>::infinity();
          intensities[i] = 0.0F;
          latest_ranges_[i] = std::numeric_limits<float>::infinity();
          latest_intensities_[i] = 0.0F;
          latest_range_stamp_ns_[i] = 0;
          latest_range_yaw_deg_[i] = std::numeric_limits<double>::quiet_NaN();
          range_yaws[i] = std::numeric_limits<double>::quiet_NaN();
        } else {
          still_have_recent_data = true;
        }
      }
      has_scan_data_ = still_have_recent_data;
    }

    if (scan_deskew_enabled_ && have_reference_yaw) {
      std::vector<float> deskewed_ranges(
        ranges.size(), std::numeric_limits<float>::infinity());
      std::vector<float> deskewed_intensities(ranges.size(), 0.0F);

      for (size_t i = 0; i < ranges.size(); ++i) {
        if (!std::isfinite(ranges[i]) || ranges[i] < range_min_m_ || ranges[i] > range_max_m_) {
          continue;
        }
        if (!std::isfinite(range_yaws[i])) {
          deskewed_ranges[i] = ranges[i];
          deskewed_intensities[i] = intensities[i];
          continue;
        }

        double yaw_delta_deg = signed_delta_deg(reference_yaw_deg, range_yaws[i]);
        yaw_delta_deg = std::max(
          -scan_deskew_max_correction_deg_,
          std::min(scan_deskew_max_correction_deg_, yaw_delta_deg));

        const double source_angle_deg =
          scan_angle_min_deg_ +
          ((static_cast<double>(i) + 0.5) / static_cast<double>(scan_bins_)) * scan_angle_span_deg_;
        const double corrected_angle_deg = normalize_signed_deg(source_angle_deg + yaw_delta_deg);
        if (corrected_angle_deg < scan_angle_min_deg_ || corrected_angle_deg >= scan_angle_max_deg_) {
          continue;
        }

        const double angle_fraction =
          (corrected_angle_deg - scan_angle_min_deg_) / scan_angle_span_deg_;
        const int corrected_bin = std::max(
          0,
          std::min(
            scan_bins_ - 1,
            static_cast<int>(std::floor(angle_fraction * static_cast<double>(scan_bins_)))));
        const size_t dest = static_cast<size_t>(corrected_bin);
        if (!std::isfinite(deskewed_ranges[dest]) || ranges[i] < deskewed_ranges[dest]) {
          deskewed_ranges[dest] = ranges[i];
          deskewed_intensities[dest] = intensities[i];
        }
      }

      ranges = std::move(deskewed_ranges);
      intensities = std::move(deskewed_intensities);
    }

    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = now();
    scan.header.frame_id = frame_id_scan_;
    scan.angle_min = static_cast<float>(deg_to_rad(scan_angle_min_deg_));
    scan.angle_increment = static_cast<float>(
      deg_to_rad(scan_angle_span_deg_) / static_cast<double>(scan_bins_));
    scan.angle_max = scan.angle_min + scan.angle_increment * static_cast<float>(scan_bins_ - 1);
    scan.scan_time = static_cast<float>(1.0 / std::max(scan_rate_hz_, 1));
    scan.time_increment = ranges.size() > 1U ?
      scan.scan_time / static_cast<float>(ranges.size() - 1U) : 0.0F;
    scan.range_min = static_cast<float>(range_min_m_);
    scan.range_max = static_cast<float>(range_max_m_);
    scan.ranges = std::move(ranges);
    scan.intensities = std::move(intensities);
    scan_pub_->publish(scan);
  }

  void handle_ascii_line(const std::string &line)
  {
    const auto parts = split_csv(line);
    if (parts.empty()) {
      return;
    }

    try {
      if (parts[0] == "IMU" && parts.size() >= 6U) {
        const double gyro_x = parts.size() >= 9U ?
          std::stod(parts[6]) : std::numeric_limits<double>::quiet_NaN();
        const double gyro_y = parts.size() >= 9U ?
          std::stod(parts[7]) : std::numeric_limits<double>::quiet_NaN();
        const double gyro_z = parts.size() >= 9U ?
          std::stod(parts[8]) : std::numeric_limits<double>::quiet_NaN();
        publish_imu(
          std::stod(parts[2]), std::stod(parts[3]), std::stod(parts[4]), parts[5],
          gyro_x, gyro_y, gyro_z);
      } else if (parts[0] == "POSE" && parts.size() >= 5U) {
        publish_odom(std::stod(parts[2]), std::stod(parts[3]), std::stod(parts[4]));
      }
    } catch (const std::exception &ex) {
      RCLCPP_DEBUG(get_logger(), "Ignored malformed ASCII telemetry line '%s': %s", line.c_str(), ex.what());
    }
  }

  void publish_imu(
    double roll_deg,
    double pitch_deg,
    double yaw_deg,
    const std::string &status,
    double gyro_x_rads,
    double gyro_y_rads,
    double gyro_z_rads)
  {
    if (status != "OK") {
      return;
    }

    const auto now_time = now();
    if (last_imu_pub_time_.nanoseconds() != 0) {
      const double elapsed = (now_time - last_imu_pub_time_).seconds();
      const double min_period = 1.0 / std::max(imu_rate_hz_, 1);
      if (elapsed < min_period) {
        return;
      }
    }
    last_imu_pub_time_ = now_time;

    tf2::Quaternion q;
    q.setRPY(deg_to_rad(roll_deg), deg_to_rad(pitch_deg), deg_to_rad(yaw_deg));
    q.normalize();

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now_time;
    imu.header.frame_id = frame_id_imu_;
    imu.orientation.x = q.x();
    imu.orientation.y = q.y();
    imu.orientation.z = q.z();
    imu.orientation.w = q.w();
    imu.orientation_covariance[0] = 0.05;
    imu.orientation_covariance[4] = 0.05;
    imu.orientation_covariance[8] = 0.10;
    if (std::isfinite(gyro_x_rads) && std::isfinite(gyro_y_rads) && std::isfinite(gyro_z_rads)) {
      imu.angular_velocity.x = gyro_x_rads;
      imu.angular_velocity.y = gyro_y_rads;
      imu.angular_velocity.z = gyro_z_rads;
      imu.angular_velocity_covariance[0] = 0.02;
      imu.angular_velocity_covariance[4] = 0.02;
      imu.angular_velocity_covariance[8] = 0.02;
    } else {
      imu.angular_velocity_covariance[0] = -1.0;
    }
    imu.linear_acceleration_covariance[0] = -1.0;
    imu_pub_->publish(imu);
  }

  void handle_robot_state_packet(const std::vector<uint8_t> &packet)
  {
    const float x = read_f32_le(packet, 2);
    const float y = read_f32_le(packet, 6);
    const float heading_deg = read_f32_le(packet, 10);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading_deg)) {
      return;
    }
    publish_odom(x, y, heading_deg);
  }

  void publish_odom(double x, double y, double yaw_deg)
  {
    const double ros_yaw_deg = odom_yaw_offset_deg_ + (odom_yaw_sign_ * yaw_deg);
    {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      current_odom_yaw_deg_ = normalize_signed_deg(ros_yaw_deg);
      odom_yaw_valid_ = true;
    }

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, deg_to_rad(ros_yaw_deg));
    q.normalize();

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = now();
    odom.header.frame_id = frame_id_odom_;
    odom.child_frame_id = frame_id_base_;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.pose.covariance[0] = 0.05;
    odom.pose.covariance[7] = 0.05;
    odom.pose.covariance[35] = 0.10;
    odom.twist.covariance[0] = -1.0;
    if (publish_firmware_odom_) {
      odom_pub_->publish(odom);
    }

    if (publish_odom_tf_) {
      std::lock_guard<std::mutex> lock(odom_tf_mutex_);
      latest_odom_tf_.header.frame_id = frame_id_odom_;
      latest_odom_tf_.child_frame_id = frame_id_base_;
      latest_odom_tf_.transform.translation.x = x;
      latest_odom_tf_.transform.translation.y = y;
      latest_odom_tf_.transform.rotation = odom.pose.pose.orientation;
      have_odom_tf_ = true;
    }
  }

  void publish_latest_odom_tf()
  {
    if (!publish_odom_tf_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    {
      std::lock_guard<std::mutex> lock(odom_tf_mutex_);
      if (!have_odom_tf_) {
        return;
      }
      tf = latest_odom_tf_;
    }

    tf.header.stamp = now();
    tf_broadcaster_->sendTransform(tf);
  }

  void handle_grid_packet(const std::vector<uint8_t> &packet)
  {
    const uint8_t marker = packet[1];
    const uint16_t width = read_u16_le(packet, 2);
    const uint16_t height = read_u16_le(packet, 4);
    const float resolution = read_f32_le(packet, 6);
    const float origin_x = read_f32_le(packet, 10);
    const float origin_y = read_f32_le(packet, 14);
    const size_t cell_count = static_cast<size_t>(width) * static_cast<size_t>(height);
    if (packet.size() != 18U + cell_count + 1U || resolution <= 0.0F) {
      return;
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = now();
    grid.header.frame_id = frame_id_map_;
    grid.info.map_load_time = grid.header.stamp;
    grid.info.resolution = resolution;
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(cell_count, -1);

    for (size_t i = 0; i < cell_count; ++i) {
      const uint8_t value = packet[18U + i];
      if (marker == 0x5DU) {
        grid.data[i] = value == 2U ? 100 : (value == 1U ? 0 : -1);
      } else {
        grid.data[i] = value >= 135U ? 100 : (value <= 90U ? 0 : -1);
      }
    }

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      current_grid_ = grid;
      have_grid_ = true;
    }

    grid_pub_->publish(grid);
  }

  void handle_grid_delta_packet(const std::vector<uint8_t> &packet)
  {
    const uint16_t cell_count = read_u16_le(packet, 6);
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (!have_grid_) {
      return;
    }

    for (uint16_t i = 0; i < cell_count; ++i) {
      const size_t offset = 8U + static_cast<size_t>(i) * 3U;
      const uint8_t x = packet[offset];
      const uint8_t y = packet[offset + 1U];
      const uint8_t value = packet[offset + 2U];
      if (x >= current_grid_.info.width || y >= current_grid_.info.height) {
        continue;
      }
      const size_t index = static_cast<size_t>(y) * current_grid_.info.width + x;
      current_grid_.data[index] = value >= 135U ? 100 : (value <= 90U ? 0 : -1);
    }

    current_grid_.header.stamp = now();
    grid_pub_->publish(current_grid_);
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!forward_cmd_vel_) {
      return;
    }
    std::ostringstream stream;
    stream << cmd_vel_prefix_ << "," << msg->linear.x << "," << msg->angular.z << "\n";
    const std::string command = stream.str();

    std::shared_ptr<tcp::socket> active_socket;
    {
      std::lock_guard<std::mutex> lock(socket_mutex_);
      active_socket = socket_;
    }
    if (!active_socket || !active_socket->is_open()) {
      return;
    }
    boost::system::error_code error;
    std::lock_guard<std::mutex> write_lock(socket_write_mutex_);
    boost::asio::write(*active_socket, boost::asio::buffer(command), error);
    if (error) {
      RCLCPP_WARN(get_logger(), "Failed to forward /cmd_vel: %s", error.message().c_str());
    }
  }

  std::string esp8266_ip_;
  int esp8266_port_;
  int reconnect_delay_ms_;
  int scan_rate_hz_;
  int imu_rate_hz_;
  std::string frame_id_base_;
  std::string frame_id_scan_;
  std::string frame_id_imu_;
  std::string frame_id_odom_;
  std::string frame_id_map_;
  std::string scan_topic_;
  double laser_height_m_;
  int scan_bins_;
  double scan_angle_min_deg_;
  double scan_angle_max_deg_;
  double scan_angle_offset_deg_;
  double scan_angle_span_deg_;
  bool scan_angle_invert_;
  double range_min_m_;
  double range_max_m_;
  double scan_stale_timeout_sec_;
  bool publish_static_tf_;
  bool publish_odom_tf_;
  bool publish_firmware_odom_;
  std::string firmware_odom_topic_;
  double odom_yaw_sign_;
  double odom_yaw_offset_deg_;
  int odom_tf_rate_hz_;
  bool forward_cmd_vel_;
  std::string cmd_vel_prefix_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr scan_timer_;
  rclcpp::TimerBase::SharedPtr odom_tf_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  boost::asio::io_context io_context_;
  std::shared_ptr<tcp::socket> socket_;
  std::mutex socket_mutex_;
  std::mutex socket_write_mutex_;
  std::thread network_thread_;
  std::atomic<bool> stop_requested_{false};

  std::mutex parser_mutex_;
  std::vector<uint8_t> rx_buffer_;
  std::string ascii_line_;
  uint64_t parser_resync_count_{0};
  uint64_t checksum_error_count_{0};

  std::mutex scan_mutex_;
  std::vector<float> latest_ranges_;
  std::vector<float> latest_intensities_;
  std::vector<int64_t> latest_range_stamp_ns_;
  std::vector<double> latest_range_yaw_deg_;
  bool has_scan_data_{false};
  bool scan_deskew_enabled_;
  double scan_deskew_max_correction_deg_;
  bool odom_yaw_valid_{false};
  double current_odom_yaw_deg_{std::numeric_limits<double>::quiet_NaN()};
  rclcpp::Time last_imu_pub_time_;

  std::mutex grid_mutex_;
  nav_msgs::msg::OccupancyGrid current_grid_;
  bool have_grid_{false};

  std::mutex odom_tf_mutex_;
  geometry_msgs::msg::TransformStamped latest_odom_tf_;
  bool have_odom_tf_{false};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<STM32TcpBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
