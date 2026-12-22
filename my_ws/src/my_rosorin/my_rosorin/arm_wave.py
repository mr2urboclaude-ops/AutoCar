"""Lesson 4: moving the 5-DOF arm + gripper with bus-servo pulses.

Servo IDs 1-5 are the arm joints, ID 10 is the gripper. Positions are
pulses 0-1000 (500 = centre). The start/end pose matches Hiwonder's
init pose (driver/controller/config/init_pose.yaml).
Needs `ros2 launch controller controller.launch.py` (it starts the servo
controller). Keep clear of the arm while it moves.
"""
import time

import rclpy
from rclpy.node import Node
from servo_controller_msgs.msg import ServoPosition, ServosPosition

INIT_POSE = {1: 500, 2: 730, 3: 150, 4: 150, 5: 500, 10: 500}


class ArmWave(Node):
    def __init__(self):
        super().__init__('arm_wave')
        self.pub = self.create_publisher(ServosPosition, 'servo_controller', 1)

    def go(self, pose, duration):
        msg = ServosPosition()
        msg.duration = float(duration)
        msg.position_unit = 'pulse'
        msg.position = [ServoPosition(id=i, position=float(p)) for i, p in pose.items()]
        self.pub.publish(msg)
        time.sleep(duration)

    def run(self):
        time.sleep(1.0)
        self.go(INIT_POSE, 1.5)
        raised = {**INIT_POSE, 2: 500, 3: 400, 4: 400}
        self.go(raised, 1.5)
        for _ in range(3):
            self.go({**raised, 1: 350}, 0.5)
            self.go({**raised, 1: 650}, 0.5)
        self.go({**raised, 10: 200}, 0.5)   # open gripper
        self.go({**raised, 10: 500}, 0.5)   # close gripper
        self.go(INIT_POSE, 1.5)


def main():
    rclpy.init()
    node = ArmWave()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
