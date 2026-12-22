# ROSOrin Pro study guide

Order to learn in. Each step names the vendor code to read (under
`vendor/ROSOrin-Pro/ROS2/src_ros2/src/`) and what to run on the robot.
Official manual: https://wiki.hiwonder.com/projects/rosorin-pro/en/latest/

## 0. Connect
- Hotspot `HW…`, password `hiwonder`; robot IP `192.168.149.1`.
- SSH: `ubuntu`/`ubuntu` (Orin Nano/NX), `hiwonder`/`hiwonder` (Jetson Nano, ROS 2 in Docker), `pi`/`raspberrypi` (Pi 5).
- Desktop: NoMachine (Jetson; Orin needs a monitor or virtual display) or VNC (Pi 5).
- The robot auto-starts everything (`bringup.launch.py`) via `start_app_node.service`.
  Before running your own nodes: `sudo systemctl stop start_app_node.service`.

## 1. ROS 2 basics on the real robot — `my_rosorin hello_robot`
- Read: `driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py` (topics) and `..._sdk.py` (serial protocol to the STM32 at `/dev/rrc`, 1 Mbaud).
- Try: `ros2 topic list`, `ros2 topic echo /ros_robot_controller/battery`, `ros2 interface show ros_robot_controller_msgs/msg/BuzzerState`.

## 2. Chassis & kinematics — `drive_square`
- Read: `driver/controller/controller/odom_publisher_node.py` and `mecanum.py`/`ackermann.py`. Manual ch. 2.
- Try: `ros2 launch peripherals teleop_key_control.launch.py` (W/A/S/D), then calibration: `ros2 launch calibration linear_calib.launch.py` / `angular_calib.launch.py`.
- Exercise: close the loop — use `/odom` to turn exactly 90°.

## 3. LiDAR — `lidar_avoid`
- Read: `peripherals/launch/lidar.launch.py`, `app/app/lidar_controller.py`. Manual ch. 3.
- Exercise: add wall-following mode.

## 4. Robotic arm — `arm_wave`
- Read: `driver/servo_controller/`, `driver/kinematics/` (inverse kinematics service). Manual ch. 8–9 (MoveIt/Gazebo).
- Exercise: call the kinematics service to move the gripper to an (x, y, z) point.

## 5. Camera & vision
- Read: `peripherals/launch/depth_camera.launch.py`, then `example/example/color_detect`, `color_track`, `qrcode`, `yolo_detect`. Manual ch. 4, 6, 7.

## 6. SLAM & navigation (manual ch. 5)
- `ros2 launch slam slam.launch.py` + `ros2 launch slam rviz_slam.launch.py` + teleop.
- Save: `cd ~/ros2_ws/src/slam/maps && ros2 run nav2_map_server map_saver_cli -f "map_01" --ros-args -p map_subscribe_transient_local:=true`
- Navigate: `ros2 launch navigation navigation.launch.py map:=map_01` + `ros2 launch navigation rviz_navigation.launch.py`
- 3D: `slam rtabmap_slam.launch.py`, `navigation rtabmap_navigation.launch.py`.
- Stop all: `~/.stop_ros.sh`

## 7. Voice, large models, OpenClaw (manual ch. 10, 12, 13)
- `large_models/`, `large_models_examples/` (LLM/VLM control; needs API keys), `openclaw_controller/`, and `vendor/OpenClaw/` (skills + agent prompts).
