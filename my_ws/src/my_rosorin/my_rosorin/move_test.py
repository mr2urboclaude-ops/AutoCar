"""Movement accuracy test: drive straight or spin in place, then compare what the
robot *thinks* it did with independent measurements.

  ros2 run my_rosorin move_test --ros-args -p mode:=linear   # 1.0 m forward
  ros2 run my_rosorin move_test --ros-args -p mode:=angular  # one full turn left

Needs the controller + LiDAR running (base.launch.py). What it reports:
  command - odom_raw: Hiwonder integrates the *commanded* speed (no encoders!)
            x linear_correction_factor, so slip and bumps are invisible to it
  fused   - odom (EKF: commanded speed + IMU gyro). This is what the test stops on.
  lidar   - linear: change in distance to whatever is straight ahead;
            angular: how far the scan after the turn is rotated vs before.
Then measure with a tape measure / floor tape and compare.

Safety: hard time limit, and zero speed is sent several times on every exit
(the motor board keeps the last command otherwise).
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MoveTest(Node):
    def __init__(self):
        super().__init__('move_test')
        self.mode = self.declare_parameter('mode', 'linear').value
        self.distance = self.declare_parameter('distance', 1.0).value      # m
        self.speed = self.declare_parameter('speed', 0.15).value           # m/s
        self.turn_speed = self.declare_parameter('turn_speed', 0.5).value  # rad/s
        self.cmd = self.create_publisher(Twist, 'controller/cmd_vel', 10)
        self.odom = self.raw = self.scan = None
        self.create_subscription(Odometry, 'odom', lambda m: setattr(self, 'odom', m), 10)
        self.create_subscription(Odometry, 'odom_raw', lambda m: setattr(self, 'raw', m), 10)
        self.create_subscription(LaserScan, 'scan_raw', lambda m: setattr(self, 'scan', m),
                                 qos_profile_sensor_data)

    # ---------- helpers ----------
    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def stop(self):
        for _ in range(5):
            self.cmd.publish(Twist())
            self.spin_for(0.05)

    def fresh_scan(self):
        """Average a few scans so one noisy reading doesn't decide the result."""
        scans = []
        while len(scans) < 5:
            self.scan = None
            t0 = time.time()
            while self.scan is None and time.time() - t0 < 2.0:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.scan is None:
                return None
            scans.append(self.scan)
        n = min(len(s.ranges) for s in scans)
        out = []
        for i in range(n):
            vals = sorted(s.ranges[i] for s in scans if math.isfinite(s.ranges[i]) and s.ranges[i] > 0.05)
            out.append(vals[len(vals) // 2] if vals else float('nan'))
        return scans[0], out

    def front_distance(self, scan, ranges):
        # lidar_frame is mounted rotated 180 deg, so the robot's front is angle pi in that frame.
        vals = []
        for i, r in enumerate(ranges):
            a = wrap(scan.angle_min + i * scan.angle_increment - math.pi)
            if abs(a) < math.radians(2.0) and math.isfinite(r):
                vals.append(r)
        vals.sort()
        return vals[len(vals) // 2] if vals else None

    @staticmethod
    def scan_rotation(scan, before, after):
        """Best circular shift (deg) aligning the after-scan onto the before-scan."""
        n = min(len(before), len(after))
        best = (float('inf'), 0)
        for k in range(-n // 8, n // 8 + 1):          # search +-45 deg
            errs = [abs(before[i] - after[(i + k) % n]) for i in range(0, n, 2)
                    if math.isfinite(before[i]) and math.isfinite(after[(i + k) % n])]
            if len(errs) > n // 8:
                errs.sort()
                score = errs[len(errs) // 2]
                if score < best[0]:
                    best = (score, k)
        return math.degrees(best[1] * scan.angle_increment), best[0]

    # ---------- tests ----------
    def wait_ready(self):
        t0 = time.time()
        while (self.odom is None or self.raw is None) and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.odom is None or self.raw is None:
            raise RuntimeError('no odom / odom_raw: is base.launch.py running?')

    def run_linear(self):
        s0 = self.fresh_scan()
        front0 = self.front_distance(*s0) if s0 else None
        if front0 is not None and front0 < self.distance + 0.35:
            self.get_logger().error(f'Only {front0:.2f} m clear ahead; need {self.distance + 0.35:.2f} m. Not moving.')
            return
        p0, r0 = self.odom.pose.pose.position, self.raw.pose.pose.position
        tw = Twist()
        deadline = time.time() + self.distance / self.speed * 2.0 + 3.0
        while time.time() < deadline:
            p = self.odom.pose.pose.position
            done = math.hypot(p.x - p0.x, p.y - p0.y)
            left = self.distance - done
            if left <= 0.005:
                break
            tw.linear.x = max(0.05, min(self.speed, left * 1.5))   # slow down near the end
            self.cmd.publish(tw)
            self.spin_for(0.05)
        self.stop()
        self.spin_for(1.0)
        p, r = self.odom.pose.pose.position, self.raw.pose.pose.position
        fused = math.hypot(p.x - p0.x, p.y - p0.y)
        wheels = math.hypot(r.x - r0.x, r.y - r0.y)
        s1 = self.fresh_scan()
        front1 = self.front_distance(*s1) if s1 else None
        lidar = (front0 - front1) if (front0 and front1) else None
        self.get_logger().info('RESULT linear: fused odom %.3f m | command %.3f m | lidar %s'
                               % (fused, wheels, f'{lidar:.3f} m' if lidar else 'n/a (nothing ahead)'))

    def run_angular(self):
        s0 = self.fresh_scan()
        y_prev, yr_prev = yaw_of(self.odom.pose.pose.orientation), yaw_of(self.raw.pose.pose.orientation)
        turned = turned_raw = 0.0
        target = 2.0 * math.pi
        tw = Twist()
        deadline = time.time() + target / self.turn_speed * 2.0 + 3.0
        while time.time() < deadline:
            y, yr = yaw_of(self.odom.pose.pose.orientation), yaw_of(self.raw.pose.pose.orientation)
            turned += wrap(y - y_prev)
            turned_raw += wrap(yr - yr_prev)
            y_prev, yr_prev = y, yr
            left = target - turned
            if left <= math.radians(0.5):
                break
            tw.angular.z = max(0.15, min(self.turn_speed, left * 1.5))
            self.cmd.publish(tw)
            self.spin_for(0.05)
        self.stop()
        self.spin_for(1.0)
        y, yr = yaw_of(self.odom.pose.pose.orientation), yaw_of(self.raw.pose.pose.orientation)
        turned += wrap(y - y_prev)
        turned_raw += wrap(yr - yr_prev)
        s1 = self.fresh_scan()
        lidar = ''
        if s0 and s1:
            off, fit = self.scan_rotation(s0[0], s0[1], s1[1])
            # robot over-turned by d (CCW) -> world appears rotated by -d -> best shift = -d
            lidar = f'lidar says real turn = {360.0 - off:.1f} deg (fit {fit * 100:.1f} cm)'
        self.get_logger().info('RESULT angular: fused odom %.1f deg | command %.1f deg | %s'
                               % (math.degrees(turned), math.degrees(turned_raw), lidar))


def main():
    rclpy.init()
    node = MoveTest()
    try:
        node.wait_ready()
        node.run_angular() if node.mode == 'angular' else node.run_linear()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
