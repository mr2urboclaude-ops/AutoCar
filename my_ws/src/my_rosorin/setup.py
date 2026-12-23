from glob import glob
from setuptools import setup

package_name = 'my_rosorin'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'hello_robot = my_rosorin.hello_robot:main',
            'drive_square = my_rosorin.drive_square:main',
            'lidar_avoid = my_rosorin.lidar_avoid:main',
            'arm_wave = my_rosorin.arm_wave:main',
            'cmd_vel_watchdog = my_rosorin.cmd_vel_watchdog:main',
            'move_test = my_rosorin.move_test:main',
            'patrol = my_rosorin.patrol:main',
            'find_objects = my_rosorin.find_objects:main',
        ],
    },
)
