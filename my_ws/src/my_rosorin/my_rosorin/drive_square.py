"""Lesson 2: open-loop motion with geometry_msgs/Twist.

Drives forward, turns ~90 degrees, four times. Publishes to
`controller/cmd_vel`, the same topic Hiwonder's keyboard teleop uses;
odom_publisher_node converts it into motor speeds for the chassis type
set by MACHINE_TYPE. Needs `ros2 launch controller controller.launch.py`.

Put the robot on the floor with ~1 m of clear space. Ctrl+C stops it.
Parameters: speed (m/s), side (m), turn_speed (rad/s).
"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DriveSquare(Node):
    def __init__(self):
        super().__init__('drive_square')
        self.speed = self.declare_parameter('speed', 0.15).value
        self.side = self.declare_parameter('side', 0.5).value
        self.turn_speed = self.declare_parameter('turn_speed', 0.8).value
        self.pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)

    def move(self, linear, angular, duration):
        msg = Twist()
        msg.linear.x = linear
        msg.angular.z = angular
        end = time.monotonic() + duration
        while time.monotonic() < end and rclpy.ok():
            self.pub.publish(msg)   # re-publish at 20 Hz so the base keeps moving
            time.sleep(0.05)

    def stop(self):
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)

    def run(self):
        time.sleep(1.0)  # let the publisher connect
        for i in range(4):
            self.get_logger().info(f'Side {i + 1}')
            self.move(self.speed, 0.0, self.side / self.speed)
            self.stop()
            self.move(0.0, self.turn_speed, (math.pi / 2) / self.turn_speed)
            self.stop()


def main():
    rclpy.init()
    node = DriveSquare()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
