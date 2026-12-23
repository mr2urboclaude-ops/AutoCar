"""Navigate on a saved map with the same safe settings that worked for exploration
(no reversing, no recovery moves, 0.18 m/s, 0.5 rad/s, real footprint, wide inflation).

  1. Robot base, LiDAR, camera (Hiwonder robot.launch)               t = 0 s
  2. Nav2 container + map_server + AMCL localisation                 t = 10 s
  3. Planner / controller / bt_navigator (our safer DWB file)        t = 10 s

Run on the robot AFTER `sudo systemctl stop start_app_node.service`:
  ros2 launch my_rosorin navigate.launch.py map:=home_map_2026-12-22
Maps live in ~/ros2_ws/src/slam/maps/<name>.yaml.
AMCL assumes the robot starts where the map was started (0, 0, facing 0);
otherwise set "2D Pose Estimate" in RViz:  ros2 launch navigation rviz_navigation.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    me = get_package_share_directory('my_rosorin')
    # need_compile=False layout: Hiwonder's launch/include and maps live in the source tree
    src = os.path.expanduser('~/ros2_ws/src')
    params = os.path.join(me, 'config', 'explore_nav2_params.yaml')
    map_name = LaunchConfiguration('map').perform(context)
    map_yaml = map_name if map_name.endswith('.yaml') else os.path.join(src, 'slam', 'maps', map_name + '.yaml')
    if not os.path.exists(map_yaml):
        raise RuntimeError(f'map not found: {map_yaml}')

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(src, 'slam', 'launch', 'include', 'robot.launch.py')),
        launch_arguments={'sim': 'false', 'master_name': os.environ.get('MASTER', '/'),
                          'robot_name': os.environ.get('HOST', '/')}.items())

    container = Node(
        name='nav2_container', package='rclcpp_components',
        executable='component_container_isolated', output='screen',
        parameters=[params, {'autostart': True}],
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])

    common = {'namespace': '', 'use_namespace': 'false', 'use_sim_time': 'false',
              'autostart': 'true', 'params_file': params}
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(src, 'navigation', 'launch', 'include', 'localization.launch.py')),
        launch_arguments={**common, 'map': map_yaml, 'container_name': 'nav2_container'}.items())
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(me, 'launch', 'include_nav2_explore.launch.py')),
        launch_arguments={**common, 'use_teb': 'false'}.items())

    return [robot, TimerAction(period=10.0, actions=[container, localization, navigation])]


def generate_launch_description():
    from launch.actions import DeclareLaunchArgument
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='home_map_2026-12-22'),
        OpaqueFunction(function=setup),
    ])
