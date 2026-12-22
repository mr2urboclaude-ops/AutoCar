"""Lesson 3: a reactive behaviour from LiDAR data.

Drives forward; if anything is closer than `stop_distance` in the front
sector, it turns in place toward the side with more free space.
Needs controller.launch.py and `ros2 launch peripherals lidar.launch.py`.
Subscribes to `scan` by default; remap with `--ros-args -r scan:=/scan_raw`
if your setup publishes there (check with `ros2 topic list`).
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class LidarAvoid(Node):
    def __init__(self):
        super().__init__('lidar_avoid')
        self.speed = self.declare_parameter('speed', 0.12).value
        self.turn_speed = self.declare_parameter('turn_speed', 0.8).value
        self.stop_distance = self.declare_parameter('stop_distance', 0.35).value
        self.front_half_angle = math.radians(self.declare_parameter('front_half_angle_deg', 30.0).value)
        self.pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def min_in_sector(self, scan, lo, hi):
        best = math.inf
        for i, r in enumerate(scan.ranges):
            a = math.atan2(math.sin(scan.angle_min + i * scan.angle_increment),
                           math.cos(scan.angle_min + i * scan.angle_increment))
            if lo <= a <= hi and scan.range_min < r < scan.range_max:
                best = min(best, r)
        return best

    def on_scan(self, scan):
        front = self.min_in_sector(scan, -self.front_half_angle, self.front_half_angle)
        left = self.min_in_sector(scan, self.front_half_angle, math.pi / 2)
        right = self.min_in_sector(scan, -math.pi / 2, -self.front_half_angle)
        cmd = Twist()
        if front < self.stop_distance:
            cmd.angular.z = self.turn_speed if left > right else -self.turn_speed
        else:
            cmd.linear.x = self.speed
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = LidarAvoid()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
