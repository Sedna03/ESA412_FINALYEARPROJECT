#!/usr/bin/env python3
import argparse
import csv
import math
import time


def read_scans(path):
    scans = []
    scan = []
    with open(path, newline="", encoding="utf-8") as handle:
        for row in csv.reader(handle):
            if not row or not "".join(row).strip():
                if scan:
                    scans.append(scan)
                    scan = []
                continue
            if row[0].strip().startswith("#"):
                continue
            try:
                angle_deg = float(row[0])
                range_m = float(row[1])
            except (ValueError, IndexError):
                continue
            scan.append((angle_deg, range_m))
    if scan:
        scans.append(scan)
    return scans


def scan_to_ranges(points, bins=360, range_max=6.0):
    ranges = [math.inf] * bins
    for angle_deg, range_m in points:
        if not 0.0 < range_m <= range_max:
            continue
        wrapped = ((angle_deg + 180.0) % 360.0) - 180.0
        index = min(bins - 1, max(0, int((wrapped + 180.0) / 360.0 * bins)))
        ranges[index] = min(ranges[index], range_m)
    return ranges


def self_test():
    ranges = scan_to_ranges([(0, 1.0), (0, 0.8), (181, 2.0), (20, 99.0)])
    assert ranges[180] == 0.8
    assert ranges[1] == 2.0
    assert math.isinf(ranges[200])


def main():
    parser = argparse.ArgumentParser(description="Replay angle_deg,range_m CSV rows as ROS 2 LaserScan.")
    parser.add_argument("csv_path", nargs="?", help="CSV file. Blank lines split scans.")
    parser.add_argument("--topic", default="/scan")
    parser.add_argument("--frame-id", default="laser")
    parser.add_argument("--rate", type=float, default=10.0)
    parser.add_argument("--range-max", type=float, default=6.0)
    parser.add_argument("--once", action="store_true", help="Publish the recording once, then exit.")
    parser.add_argument("--startup-delay", type=float, default=0.0,
                        help="Seconds to wait for subscribers before replaying.")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        self_test()
        print("replay_scan_csv self-test ok")
        return
    if not args.csv_path:
        parser.error("csv_path is required unless --self-test is used")

    import rclpy
    from sensor_msgs.msg import LaserScan

    scans = read_scans(args.csv_path)
    if not scans:
        raise SystemExit("no scan rows found")

    rclpy.init()
    node = rclpy.create_node("replay_scan_csv")
    pub = node.create_publisher(LaserScan, args.topic, 10)
    period = 1.0 / max(args.rate, 0.1)

    try:
        time.sleep(max(args.startup_delay, 0.0))
        while rclpy.ok():
            for points in scans:
                msg = LaserScan()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = args.frame_id
                msg.angle_min = -math.pi
                msg.angle_max = math.pi
                msg.angle_increment = (2.0 * math.pi) / 360.0
                msg.scan_time = period
                msg.time_increment = period / 360.0
                msg.range_min = 0.2
                msg.range_max = args.range_max
                msg.ranges = scan_to_ranges(points, range_max=args.range_max)
                pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(period)
            if args.once:
                return
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
