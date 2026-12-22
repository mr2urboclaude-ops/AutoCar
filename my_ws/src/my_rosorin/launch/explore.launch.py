"""Autonomous exploration: map the room by itself while avoiding obstacles.

  1. Hiwonder SLAM (slam_toolbox + robot base, LiDAR, camera)   t = 0 s
  2. Nav2 path planning + obstacle avoidance (safer params)      t = 15 s
  3. explore_lite frontier explorer                              t = 30 s

Run on the robot AFTER `sudo systemctl stop start_app_node.service`
(the app service already owns the base/LiDAR), with explore_lite sourced:
  source ~/third_party/explore_ws/install/setup.bash
  ros2 launch my_rosorin explore.launch.py
Save the map:  ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/slam/maps/<name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    me = get_package_share_directory('my_rosorin')
    slam = get_package_share_directory('slam')
    # Hiwonder's navigation_base, but with our safer DWB controller file
    nav_base = os.path.join(me, 'launch', 'include_nav2_explore.launch.py')

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'slam.launch.py')),
        launch_arguments={'slam_method': 'slam_toolbox', 'enable_save': 'false'}.items())

    nav2_launch = IncludeLaunchDescription(
        # Hiwonder installs launch/include only in the source tree (need_compile=False layout)
        PythonLaunchDescriptionSource(nav_base),
        launch_arguments={
            'params_file': os.path.join(me, 'config', 'explore_nav2_params.yaml'),
            'use_teb': 'false',
            'use_sim_time': 'false',
            'autostart': 'true',
            'namespace': '',
            'use_namespace': 'false',
        }.items())

    # Hiwonder's navigation_base only *loads* Nav2 into this container
    # (their bringup.launch.py normally starts it).
    nav2_container = Node(
        name='nav2_container', package='rclcpp_components',
        executable='component_container_isolated', output='screen',
        parameters=[os.path.join(me, 'config', 'explore_nav2_params.yaml'), {'autostart': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])

    explore_node = Node(
        package='explore_lite', executable='explore', name='explore_node', output='screen',
        parameters=[os.path.join(me, 'config', 'explore_params.yaml')],
        condition=IfCondition(LaunchConfiguration('explore')))

    return LaunchDescription([
        # explore:=false starts mapping + Nav2 only (robot stays still) for checks
        DeclareLaunchArgument('explore', default_value='true'),
        slam_launch,
        TimerAction(period=15.0, actions=[nav2_container, nav2_launch]),
        TimerAction(period=30.0, actions=[explore_node]),
    ])
