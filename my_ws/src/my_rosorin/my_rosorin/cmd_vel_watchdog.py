"""Safety relay for remote driving (dashboards, apps on the laptop).

The ROSOrin base keeps executing the LAST velocity it received on
`controller/cmd_vel` until a new one arrives (odom_publisher_node has no
timeout). A dashboard that simply stops publishing when you release a
button would leave the robot driving.

This node listens on `dashboard/cmd_vel`, clamps the speed, forwards it to
`controller/cmd_vel`, and sends a stop if no command has arrived for
`timeout` seconds. It only publishes while it is in charge, so it does not
fight other programs (teleop, Nav2, the app) when the dashboard is idle.
"""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def clamp(v, limit):
    return max(-limit, min(limit, v))


class CmdVelWatchdog(Node):
    def __init__(self):
        super().__init__('cmd_vel_watchdog')
        self.timeout = self.declare_parameter('timeout', 0.5).value
        self.max_linear = self.declare_parameter('max_linear', 0.3).value    # m/s
        self.max_angular = self.declare_parameter('max_angular', 1.0).value  # rad/s
        self.pub = self.create_publisher(Twist, 'controller/cmd_vel', 1)
        self.create_subscription(Twist, 'dashboard/cmd_vel', self.on_cmd, 1)
        self.last_cmd = None   # time of the last dashboard command; None = idle
        self.create_timer(0.1, self.check)
        self.get_logger().info(
            f'Relaying dashboard/cmd_vel -> controller/cmd_vel, stop after {self.timeout}s of silence')

    def on_cmd(self, msg):
        out = Twist()
        out.linear.x = clamp(msg.linear.x, self.max_linear)
        out.linear.y = clamp(msg.linear.y, self.max_linear)
        out.angular.z = clamp(msg.angular.z, self.max_angular)
        self.pub.publish(out)
        self.last_cmd = time.monotonic()

    def check(self):
        if self.last_cmd is not None and time.monotonic() - self.last_cmd > self.timeout:
            for _ in range(3):
                self.pub.publish(Twist())
            self.last_cmd = None
            self.get_logger().info('No dashboard command: robot stopped')


def main():
    rclpy.init()
    node = CmdVelWatchdog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.last_cmd is not None:
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
