"""Helpers for the Lichtblick/Foxglove dashboard on the laptop.

- cmd_vel_watchdog: dashboard/cmd_vel -> controller/cmd_vel, auto-stop after 0.5 s
- a JPEG-compressed copy of the color camera (raw 640x400 is ~8 MB/s, too
  heavy for rosbridge over Wi-Fi): /dashboard/camera/compressed
Run on the robot: ros2 launch my_rosorin dashboard.launch.py
(rosbridge itself is already started by Hiwonder's bringup on port 9090.)
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='my_rosorin', executable='cmd_vel_watchdog', output='screen'),
        Node(
            package='image_transport', executable='republish', name='dashboard_camera',
            arguments=['raw', 'compressed'],
            remappings=[('in', '/depth_cam/rgb0/image_raw'),
                        ('out/compressed', '/dashboard/camera/compressed')],
            parameters=[{'out.compressed.jpeg_quality': 60}],
            output='screen'),
    ])
