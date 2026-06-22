#!/usr/bin/env python3
"""Publish and log the nearest valid range in each LaserScan."""

import csv
import math
import os


def closest_range(ranges, range_min, range_max):
    return closest_point(ranges, range_min, range_max)[0]


def closest_point(ranges, range_min, range_max):
    valid = ((r, i) for i, r in enumerate(ranges) if math.isfinite(r) and range_min <= r <= range_max)
    return min(valid, default=(math.nan, None), key=lambda point: point[0])


def self_test():
    assert closest_range([math.inf, 1.5, 0.4, math.nan], 0.2, 6.0) == 0.4
    assert math.isnan(closest_range([0.1, math.inf], 0.2, 6.0))
    assert closest_point([math.inf, 1.5, 0.4], 0.2, 6.0) == (0.4, 2)


def main():
    import rclpy
    from geometry_msgs.msg import Point
    from rclpy.node import Node
    from rviz_2d_overlay_msgs.msg import OverlayText
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32
    from visualization_msgs.msg import Marker

    class ClosestObstacleLogger(Node):
        def __init__(self):
            super().__init__("closest_obstacle_logger")
            scan_topic = self.declare_parameter("scan_topic", "/scan").value
            csv_path = self.declare_parameter("csv_path", "logs/closest_obstacle.csv").value
            directory = os.path.dirname(csv_path)
            if directory:
                os.makedirs(directory, exist_ok=True)
            self.csv_file = open(csv_path, "a", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            if self.csv_file.tell() == 0:
                self.csv_writer.writerow(["stamp_sec", "closest_obstacle_m"])
            self.distance_pub = self.create_publisher(Float32, "/closest_obstacle_distance", 10)
            self.overlay_pub = self.create_publisher(OverlayText, "/closest_obstacle_overlay", 10)
            self.line_pub = self.create_publisher(Marker, "/closest_obstacle_line", 10)
            self.create_subscription(LaserScan, scan_topic, self.handle_scan, 10)

        def destroy_node(self):
            self.csv_file.close()
            super().destroy_node()

        def handle_scan(self, scan):
            distance, index = closest_point(scan.ranges, scan.range_min, scan.range_max)
            self.distance_pub.publish(Float32(data=distance))

            overlay = OverlayText()
            overlay.action = OverlayText.ADD
            overlay.width, overlay.height = 260, 64
            overlay.horizontal_distance, overlay.vertical_distance = 12, 58
            overlay.horizontal_alignment, overlay.vertical_alignment = OverlayText.RIGHT, OverlayText.TOP
            overlay.bg_color.r = overlay.bg_color.g = overlay.bg_color.b = 0.05
            overlay.bg_color.a, overlay.line_width, overlay.text_size = 0.75, 2, 16.0
            overlay.font = "DejaVu Sans"
            overlay.fg_color.r = overlay.fg_color.g = overlay.fg_color.b = overlay.fg_color.a = 1.0
            overlay.text = f"Closest obstacle: {distance:.2f} m" if math.isfinite(distance) else "Closest obstacle: --"
            self.overlay_pub.publish(overlay)

            line = Marker()
            line.header = scan.header
            line.ns, line.id = "closest_obstacle", 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD if index is not None else Marker.DELETE
            if index is not None:
                angle = scan.angle_min + index * scan.angle_increment
                line.scale.x = 0.025
                line.color.r, line.color.g, line.color.a = 1.0, 0.85, 1.0
                line.points = [Point(), Point(x=distance * math.cos(angle), y=distance * math.sin(angle))]
            self.line_pub.publish(line)

            stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
            self.csv_writer.writerow([f"{stamp:.9f}", distance if math.isfinite(distance) else ""])
            self.csv_file.flush()

    rclpy.init()
    node = ClosestObstacleLogger()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    import sys

    if "--self-test" in sys.argv:
        self_test()
        print("navigation_metrics_logger self-test ok")
    else:
        main()
