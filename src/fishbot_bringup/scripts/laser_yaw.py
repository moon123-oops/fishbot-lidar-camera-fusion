#!/usr/bin/env python3
"""Preview a constant LaserScan yaw correction in RViz, keeping /scan for calibration."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def rotate_scan(scan, radians):
    # Keep the first ray's timestamp, sample order, and angle increment intact.
    scan.angle_min += radians
    scan.angle_max += radians
    return scan


class YawPreview(Node):
    def __init__(self):
        super().__init__('laser_yaw_preview')
        degrees = self.declare_parameter('yaw_deg', -8.2631).value
        if not math.isfinite(degrees):
            raise ValueError('yaw_deg must be finite')
        self.radians = math.radians(degrees)
        self.output = self.create_publisher(LaserScan, '/scan_corrected', qos_profile_sensor_data)
        if self.output.topic_name == self.resolve_topic_name('/scan'):
            raise ValueError('Use distinct input and output topics')
        self.create_subscription(LaserScan, '/scan', self.receive, qos_profile_sensor_data)
        self.get_logger().info(f'RViz preview: /scan -> /scan_corrected, yaw {degrees:.4f} deg')

    def receive(self, scan):
        if scan.header.frame_id != 'laser_link':
            self.get_logger().warning('Expected laser_link, skipping frame', throttle_duration_sec=5)
            return
        self.output.publish(rotate_scan(scan, self.radians))


def main():
    rclpy.init()
    node = YawPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
