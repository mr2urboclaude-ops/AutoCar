"""Patrol: click spots in RViz with "Publish Point", then the robot visits them in order.

  ros2 run my_rosorin patrol            (needs navigate.launch.py running)
  ros2 run my_rosorin patrol --ros-args -p loops:=3    # go round 3 times (0 = forever)

Each click on /clicked_point adds a numbered stop, drawn on /waypoints (RViz MarkerArray).
Control it with services (std_srvs/Trigger):
  ros2 service call /patrol/start std_srvs/srv/Trigger   # visit the stops
  ros2 service call /patrol/stop  std_srvs/srv/Trigger   # cancel the current trip, keep the stops
  ros2 service call /patrol/clear std_srvs/srv/Trigger   # stop and forget all stops
  ros2 service call /patrol/undo  std_srvs/srv/Trigger   # remove the last stop (a misclick)

Security-patrol photos (photos:=true, the default): at each stop the robot waits
settle_time seconds, then saves the latest camera frame as a JPEG in
~/patrol_photos/<start time>/lapL_stopN_HHMMSS.jpg. Copy them to the laptop with
scripts/get_patrol_photos.sh.

Object finder + voice (detect:=true, speak:=true, the defaults when photos are on):
after each photo, YOLO finds objects and the robot says e.g. "Stop two: I see a
person and a couch." A labelled copy is saved as <photo>_objects.jpg.

How it works (the lesson): Nav2 exposes an *action* called navigate_to_pose.
An action is a long-running request: you send a goal, get feedback while it runs,
and finally a result (succeeded / aborted / canceled). We send one stop at a
time and, when a result comes back, send the next.
"""
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray


class Patrol(Node):
    def __init__(self):
        super().__init__('patrol')
        self.loops = self.declare_parameter('loops', 1).value
        self.stops = []          # list of (x, y) in the map frame
        self.index = 0           # which stop we're driving to
        self.lap = 0
        self.running = False
        self.goal_handle = None
        self.photos = self.declare_parameter('photos', True).value
        self.settle_time = self.declare_parameter('settle_time', 1.5).value
        self.image_topic = self.declare_parameter('image_topic', '/depth_cam/rgb0/image_raw').value
        self.photo_dir = None
        self.latest_image = None
        self.settle_timer = None
        self.detector = self.speaker = None
        if self.photos:
            self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
            # load the AI models now (takes a few seconds) so stops aren't delayed later
            try:
                from my_rosorin.vision_voice import Detector, Speaker
                if self.declare_parameter('detect', True).value:
                    self.detector = Detector()
                if self.declare_parameter('speak', True).value:
                    self.speaker = Speaker()
            except Exception as e:      # patrol still works without them
                self.get_logger().error(f'Object finder / voice unavailable: {e}')

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(PointStamped, 'clicked_point', self.on_click, 10)
        self.markers = self.create_publisher(MarkerArray, 'waypoints', 10)
        self.create_service(Trigger, 'patrol/start', self.on_start)
        self.create_service(Trigger, 'patrol/stop', self.on_stop)
        self.create_service(Trigger, 'patrol/clear', self.on_clear)
        self.create_service(Trigger, 'patrol/undo', self.on_undo)
        # erase dots left in RViz by an earlier run (after RViz has had time to connect)
        self.clear_timer = self.create_timer(2.0, self.clear_old_markers)
        self.get_logger().info('Ready: click spots with "Publish Point" in RViz.')

    def clear_old_markers(self):
        self.clear_timer.cancel()
        self.draw()

    # ---------- camera ----------
    def on_image(self, msg):
        self.latest_image = msg

    def take_photo(self):
        """Save the newest camera frame. Returns the file path, or None."""
        msg = self.latest_image
        if msg is None or time.time() - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) > 3.0:
            self.get_logger().warn(f'No fresh camera image on {self.image_topic}; no photo.')
            return None
        try:
            import cv2
            import numpy as np
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            img = img[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif msg.encoding != 'bgr8':
                self.get_logger().warn(f'Unsupported image encoding {msg.encoding}; no photo.')
                return None
            path = os.path.join(self.photo_dir, f'lap{self.lap + 1}_stop{self.index + 1}_{time.strftime("%H%M%S")}.jpg')
            cv2.imwrite(path, img, [cv2.IMWRITE_JPEG_QUALITY, 90])
            return path
        except Exception as e:      # a camera problem must never stop the patrol
            self.get_logger().error(f'Photo failed: {e}')
            return None

    # ---------- clicks & markers ----------
    def on_click(self, msg):
        if msg.header.frame_id not in ('map', '/map'):
            self.get_logger().warn(f'ignoring point in frame {msg.header.frame_id!r} (need map)')
            return
        self.stops.append((msg.point.x, msg.point.y))
        self.get_logger().info(f'Stop {len(self.stops)} added at x={msg.point.x:.2f} y={msg.point.y:.2f}')
        self.draw()

    def draw(self):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (x, y) in enumerate(self.stops):
            active = self.running and i == self.index
            dot = Marker()
            dot.header.frame_id = 'map'
            dot.ns, dot.id, dot.type = 'stops', i, Marker.CYLINDER
            dot.pose.position.x, dot.pose.position.y = x, y
            dot.pose.orientation.w = 1.0
            dot.scale.x = dot.scale.y = 0.25
            dot.scale.z = 0.05
            dot.color.a = 0.9
            dot.color.r, dot.color.g, dot.color.b = (0.0, 1.0, 0.0) if active else (1.0, 0.5, 0.0)
            label = Marker()
            label.header.frame_id = 'map'
            label.ns, label.id, label.type = 'labels', i, Marker.TEXT_VIEW_FACING
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 0.3
            label.pose.orientation.w = 1.0
            label.scale.z = 0.3
            label.color.a = label.color.r = label.color.g = label.color.b = 1.0
            label.text = str(i + 1)
            arr.markers += [dot, label]
        self.markers.publish(arr)

    # ---------- services ----------
    def on_start(self, _req, res):
        if not self.stops:
            res.success, res.message = False, 'No stops yet: click some with Publish Point.'
        elif self.running:
            res.success, res.message = False, 'Already patrolling.'
        elif not self.nav.wait_for_server(timeout_sec=3.0):
            res.success, res.message = False, 'Nav2 is not running (navigate_to_pose not found).'
        else:
            self.running, self.index, self.lap = True, 0, 0
            if self.photos:
                self.photo_dir = os.path.expanduser(time.strftime('~/patrol_photos/%Y-%m-%d_%H%M%S'))
                os.makedirs(self.photo_dir, exist_ok=True)
            self.send_next()
            res.success, res.message = True, f'Patrolling {len(self.stops)} stops.'
        return res

    def on_stop(self, _req, res):
        self.halt()
        res.success, res.message = True, 'Stopped (stops kept).'
        return res

    def on_clear(self, _req, res):
        self.halt()
        self.stops = []
        self.draw()
        res.success, res.message = True, 'Stopped and cleared all stops.'
        return res

    def on_undo(self, _req, res):
        if self.running:
            res.success, res.message = False, 'Stop the patrol before removing stops.'
        elif not self.stops:
            res.success, res.message = False, 'No stops to remove.'
        else:
            x, y = self.stops.pop()
            self.draw()
            res.success, res.message = True, f'Removed stop {len(self.stops) + 1} at x={x:.2f} y={y:.2f}.'
        return res

    def halt(self):
        self.running = False
        if self.settle_timer is not None:
            self.settle_timer.cancel()
            self.settle_timer = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()   # Nav2 stops the wheels on cancel
            self.goal_handle = None
        self.draw()

    # ---------- driving ----------
    def send_next(self):
        x, y = self.stops[self.index]
        # face toward the following stop, so the robot is already lined up for it
        nx, ny = self.stops[(self.index + 1) % len(self.stops)]
        yaw = math.atan2(ny - y, nx - x) if (nx, ny) != (x, y) else 0.0
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.get_logger().info(f'Driving to stop {self.index + 1}/{len(self.stops)} (lap {self.lap + 1})')
        self.draw()
        self.nav.send_goal_async(goal).add_done_callback(self.on_accepted)

    def on_accepted(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Nav2 rejected the goal.')
            self.halt()
            return
        if not self.running:            # stop was pressed while the goal was being sent
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_result)

    def on_result(self, future):
        status = future.result().status
        self.goal_handle = None
        if not self.running:
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Reached stop {self.index + 1}.')
            if self.photos:
                # let the robot stop rocking before the snapshot
                self.settle_timer = self.create_timer(self.settle_time, self.after_settle)
                return
        else:
            # skip a stop it can't reach instead of giving up on the whole patrol
            self.get_logger().warn(f'Could not reach stop {self.index + 1} (status {status}); skipping it.')
        self.advance()

    def after_settle(self):
        self.settle_timer.cancel()
        self.destroy_timer(self.settle_timer)
        self.settle_timer = None
        if not self.running:
            return
        path = self.take_photo()
        if path:
            self.get_logger().info(f'Photo saved: {path}')
            self.report(path)
        self.advance()

    def report(self, path):
        """Find objects in the photo and say them (speech plays while it drives on)."""
        if self.detector is None and self.speaker is None:
            return
        sentence = f'Stop {self.index + 1}.'
        try:
            if self.detector is not None:
                import cv2
                from my_rosorin.vision_voice import describe
                found, annotated = self.detector.detect(cv2.imread(path))
                cv2.imwrite(path[:-4] + '_objects.jpg', annotated)
                sentence = f'Stop {self.index + 1}: I see {describe(found)}.'
                self.get_logger().info(sentence + '  [' + ', '.join(f'{n} {c:.0%}' for n, c, _ in found) + ']')
            if self.speaker is not None:
                self.speaker.say(sentence, wait=False)
        except Exception as e:
            self.get_logger().error(f'Object finder / voice failed: {e}')

    def advance(self):
        self.index += 1
        if self.index >= len(self.stops):
            self.index = 0
            self.lap += 1
            if self.loops and self.lap >= self.loops:
                self.get_logger().info('Patrol finished.')
                self.running = False
                self.draw()
                return
        self.send_next()


def main():
    rclpy.init()
    node = Patrol()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.halt()
        rclpy.spin_once(node, timeout_sec=0.5)   # let the cancel go out
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
