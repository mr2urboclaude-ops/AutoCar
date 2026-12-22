"""Lesson 1: talk to the STM32 board through ros_robot_controller.

Beeps the buzzer once, then prints the battery voltage a few times.
Needs: ros2 launch ros_robot_controller ros_robot_controller.launch.py
(or the full bringup) running.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt16
from ros_robot_controller_msgs.msg import BuzzerState


class HelloRobot(Node):
    def __init__(self):
        super().__init__('hello_robot')
        self.buzzer_pub = self.create_publisher(BuzzerState, 'ros_robot_controller/set_buzzer', 5)
        self.create_subscription(UInt16, 'ros_robot_controller/battery', self.on_battery, 1)
        self.readings = 0
        # Wait briefly so the publisher is matched before sending the beep.
        self.create_timer(1.0, self.beep_once)
        self.beeped = False

    def beep_once(self):
        if self.beeped:
            return
        msg = BuzzerState()
        msg.freq = 1900        # Hz
        msg.on_time = 0.2      # seconds
        msg.off_time = 0.05
        msg.repeat = 1
        self.buzzer_pub.publish(msg)
        self.beeped = True
        self.get_logger().info('Beep sent')

    def on_battery(self, msg):
        # The board reports millivolts.
        self.get_logger().info(f'Battery: {msg.data / 1000.0:.2f} V')
        self.readings += 1
        if self.readings >= 5 and self.beeped:
            raise SystemExit


def main():
    rclpy.init()
    node = HelloRobot()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
