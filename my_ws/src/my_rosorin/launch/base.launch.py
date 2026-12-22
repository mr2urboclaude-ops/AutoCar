"""Start only what the my_rosorin lessons need: chassis/servo controller + LiDAR."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    def include(pkg, path):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(pkg), path)))

    return LaunchDescription([
        include('controller', 'launch/controller.launch.py'),
        include('peripherals', 'launch/lidar.launch.py'),
    ])
