"""Find where the robot is on a saved map by matching the live LiDAR scan to it,
then (with --publish) tell AMCL via /initialpose. Moves nothing.

  python3 ~/my_tools/auto_localize.py home_map_2026-12-22            # just report
  python3 ~/my_tools/auto_localize.py home_map_2026-12-22 --publish  # report + set pose

How: every wall point the LiDAR sees is placed on the map for many candidate
positions/headings; the candidate where the points land closest to the map's
walls wins (brute-force search, then a finer search around the best).
"""
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LIDAR_X, LIDAR_YAW = 0.048, math.pi       # lidar_frame relative to base_footprint (from the URDF)
CLIP = 0.30                                # m: a point further than this from any wall counts as "wrong"


def load_map(name):
    path = name if name.endswith('.yaml') else os.path.expanduser(f'~/ros2_ws/src/slam/maps/{name}.yaml')
    meta = yaml.safe_load(open(path))
    img = cv2.imread(os.path.join(os.path.dirname(path), meta['image']), cv2.IMREAD_GRAYSCALE)
    img = np.flipud(img)                   # row 0 = lowest y, like map coordinates
    occupied = img < 100
    free = img > 250
    # distance (m) from every cell to the nearest wall
    dist = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * meta['resolution']
    return meta['resolution'], meta['origin'][:2], free, np.minimum(dist, CLIP)


def grab_points():
    rclpy.init()
    node = rclpy.create_node('auto_localize')
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    t = time.time()
    while len(scans) < 5 and time.time() - t < 8:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not scans:
        sys.exit('no /scan received: is the LiDAR running?')
    pts = []
    for m in scans:
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min < r < min(m.range_max, 8.0):
                a = m.angle_min + i * m.angle_increment + LIDAR_YAW
                pts.append((LIDAR_X + r * math.cos(a), r * math.sin(a)))
    return node, np.array(pts)


def score(points, res, origin, dist, xs, ys, yaw):
    """Mean clipped wall-distance of the scan for each (x, y) at one heading (lower = better)."""
    c, s = math.cos(yaw), math.sin(yaw)
    px = points[:, 0] * c - points[:, 1] * s
    py = points[:, 0] * s + points[:, 1] * c
    cols = ((xs[:, None] + px[None, :] - origin[0]) / res).astype(int)
    rows = ((ys[:, None] + py[None, :] - origin[1]) / res).astype(int)
    inside = (cols >= 0) & (cols < dist.shape[1]) & (rows >= 0) & (rows < dist.shape[0])
    d = np.full(cols.shape, CLIP)
    d[inside] = dist[rows[inside], cols[inside]]
    return d.mean(axis=1)


def search(points, res, origin, free, dist, cells, yaws):
    best = (1e9, 0, 0, 0)
    xs = origin[0] + (cells[:, 1] + 0.5) * res
    ys = origin[1] + (cells[:, 0] + 0.5) * res
    for yaw in yaws:
        sc = score(points, res, origin, dist, xs, ys, yaw)
        i = int(np.argmin(sc))
        if sc[i] < best[0]:
            best = (float(sc[i]), float(xs[i]), float(ys[i]), float(yaw))
    return best


def main():
    names = [a for a in sys.argv[1:] if not a.startswith('-')]
    name = names[0] if names else 'home_map_2026-12-22'
    print(f'matching against map: {name}')
    res, origin, free, dist = load_map(name)
    node, pts = grab_points()
    rng = np.random.default_rng(0)
    coarse_pts = pts[rng.choice(len(pts), min(150, len(pts)), replace=False)]

    # 1) coarse: every free cell 15 cm apart, every 3 degrees
    cells = np.argwhere(free)
    cells = cells[(cells[:, 0] % 3 == 0) & (cells[:, 1] % 3 == 0)]
    yaws = np.radians(np.arange(0, 360, 3))
    results = []
    for yaw in yaws:   # keep the best few distinct candidates, to judge ambiguity
        xs = origin[0] + (cells[:, 1] + 0.5) * res
        ys = origin[1] + (cells[:, 0] + 0.5) * res
        sc = score(coarse_pts, res, origin, dist, xs, ys, yaw)
        for i in np.argsort(sc)[:3]:
            results.append((float(sc[i]), float(xs[i]), float(ys[i]), float(yaw)))
    results.sort()

    # 2) fine search around the best candidate, with all points
    _, bx, by, byaw = results[0]
    r, c = int((by - origin[1]) / res), int((bx - origin[0]) / res)
    near = np.array([(rr, cc) for rr in range(r - 4, r + 5) for cc in range(c - 4, c + 5)
                     if 0 <= rr < free.shape[0] and 0 <= cc < free.shape[1]])
    fine = search(pts, res, origin, free, dist, near, byaw + np.radians(np.arange(-3, 3.01, 0.5)))
    err, x, y, yaw = fine
    # runner-up that is clearly a different place or heading
    rival = next((s for s in results[1:] if math.hypot(s[1] - x, s[2] - y) > 0.5
                  or abs(math.remainder(s[3] - yaw, 2 * math.pi)) > math.radians(20)), None)
    print(f'BEST x={x:.2f} y={y:.2f} heading={math.degrees(yaw):.0f} deg | '
          f'avg miss {err * 100:.1f} cm ({len(pts)} points)')
    if rival:
        print(f'next-best different spot: x={rival[1]:.2f} y={rival[2]:.2f} '
              f'heading={math.degrees(rival[3]):.0f} deg | avg miss {rival[0] * 100:.1f} cm (coarse)')

    if '--publish' in sys.argv:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3) ** 2
        msg.pose.covariance = cov
        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        for _ in range(3):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.3)
        print('Pose sent to AMCL (/initialpose).')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
