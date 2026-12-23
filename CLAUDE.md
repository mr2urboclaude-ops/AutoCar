# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

The user's robot has a **Jetson Orin NX** (confirmed on the device 2026-12-21): Ubuntu 22.04, native ROS 2 Humble (no Docker), SSH as `ubuntu`, USB IP `192.168.55.1`. Since 2026-12-21 the robot joins the home Wi-Fi (STA mode, `~/wifi_manager/wifi_conf.py`, backup `wifi_conf.py.bak`) at `192.168.4.30` (DHCP — may change unless reserved on the router). Holding KEY1 5–10 s restores the `HW-…` hotspot (192.168.149.1). `MACHINE_TYPE=ROSOrin_Mecanum_Pro`, `LIDAR_TYPE=SCLIDAR`, `DEPTH_CAMERA_TYPE=aurora`, `need_compile=False` (set in `~/ros2_ws/.robotrc`).

Headless desktop: no monitor is attached, so `/etc/X11/xorg.conf` on the robot was changed (2026-12-21) to fake a 1920×1080 monitor (`ConnectedMonitor "DFP-0"` + `CustomEDID` → `/etc/X11/virtual-1080p.edid`) so NoMachine shows a desktop. To undo: restore `/etc/X11/xorg.conf.before-virtual-display` and run `sudo systemctl restart gdm3`. If a real screen is plugged into DP-0 later, the fake EDID may override it.

Arm diagnosis: `scripts/servo_check.py` (run on the robot with the app service stopped). `/controller_manager/servo_states` shows *commanded* positions, so it looks normal even when servos are silent. `bus_servo/get_state` takes `{cmd: [{id: 1, get_id: 1}]}`.

A learning workspace for the **Hiwonder ROSOrin Pro** (ROS 2 Humble mobile robot: mecanum/Ackermann/tank chassis, 5-DOF arm + gripper, TOF LiDAR, depth camera, STM32 controller board). Code runs **on the robot**, not on this PC (this PC has no ROS installed).

- `my_ws/src/my_rosorin/` — our own ament_python package (lesson nodes). This is where new work goes.
- `vendor/` — unmodified downloads from GitHub, for reference only; don't edit:
  - `ROSOrin-Pro/` — `Hiwonder/ROSOrin-Pro` branch `orin-nx` (identical tree to `orin-nano`). `ROS2/src_ros2/src/` is the robot's `~/ros2_ws/src`; `STM32/` is the controller firmware hex.
  - `ROSOrin-Pro-jetson-nano/` — that branch only has the firmware hex.
  - `OpenClaw/` — `Hiwonder/OpenClaw` (AI agent skills + `openclaw_controller`).
- `docs/STUDY_GUIDE.md` — learning path and the verified robot commands.

## Robot access & workflow

- Hotspot `HW…` / `hiwonder`, IP `192.168.149.1`. SSH user/password `ubuntu`/`ubuntu` for Orin Nano/NX (`hiwonder` on Jetson Nano where ROS runs in Docker; `pi` on Pi 5).
- Robot shell is **zsh**; `~/.zshrc` sets the env vars that vendor launch files read via `os.environ[...]` (they crash if unset): `MACHINE_TYPE` (`ROSOrin_Mecanum`, `ROSOrin_Acker`, `ROSOrin_Tank[_Pro]`), `need_compile` (`True` → use `get_package_share_directory`, else hardcoded `/home/ubuntu/ros2_ws/src/...` paths), `LIDAR_TYPE`, `DEPTH_CAMERA_TYPE`, `ASR_LANGUAGE`, `HOST`, `MASTER`.
- Auto-start: `start_app_node.service` runs `ros2 launch bringup bringup.launch.py`. Stop it before running your own nodes, since it owns the serial port and publishes cmd_vel: `sudo systemctl stop start_app_node.service`.
- Deploy & build: `scripts/deploy.sh [user@host]` (default the Wi-Fi IP) (rsync + `colcon build --symlink-install --packages-select my_rosorin` on the robot).
- Mapping/navigation/patrol commands and RViz usage: `docs/STUDY_GUIDE.md` (section "Mapping, navigation & patrol"). Robot helpers (`stopall.sh`, `savemap.sh`, `st.py`, `navigate.rviz`) live in `scripts/robot/` and are synced to `~/my_tools` on the robot.
- On the robot: `ros2 launch my_rosorin base.launch.py` (controller + LiDAR), then `ros2 run my_rosorin <hello_robot|drive_square|lidar_avoid|arm_wave>`.
- Locally you can only syntax-check: `python3 -m py_compile my_ws/src/my_rosorin/my_rosorin/*.py`.

## Vendor architecture (what you need to read several files to see)

- **Two-layer control:** STM32 board ↔ `ros_robot_controller` node over serial `/dev/rrc` @ 1 Mbaud (`ros_robot_controller_sdk.py`). That node exposes `ros_robot_controller/{set_motor,set_buzzer,set_led,set_rgb,set_oled,bus_servo/set_position,pwm_servo/set_state,imu_raw,battery(mV),button,sbus,joy}`.
- **Motion:** `controller/odom_publisher_node.py` subscribes to `controller/cmd_vel` (teleop and our nodes), `cmd_vel` (Nav2) and `app/cmd_vel`. It converts Twist to wheel speeds per `MACHINE_TYPE` (`mecanum.py`, `ackermann.py`), and publishes `odom_raw`. **`odom_raw` is not from wheel encoders**: it integrates the *commanded* Twist (`cmd_vel_callback`), so slip and bumps are invisible to it; heading comes mainly from the IMU via the EKF. `linear_correction_factor` scales only `odom_raw` position, which the EKF ignores (it fuses velocities). Movement test (2026-12-22, `ros2 run my_rosorin move_test -p mode:=linear|angular`): 1 m straight = ~100 cm measured; 360° turn = ~363° real (motors turn ~7% less than commanded, gyro compensates). No calibration needed. `controller.launch.py` also starts the IMU filter and the `robot_localization` EKF (fusing to `odom`), plus the servo controller.
- **Arm:** `servo_controller` subscribes to `servo_controller` (`servo_controller_msgs/ServosPosition`, pulses 0–1000, 500 = centre). Servo IDs 1–5 are the joints and 10 is the gripper; the init pose is in `driver/controller/config/init_pose.yaml`. IK lives in `driver/kinematics`.
- **LiDAR:** `peripherals/launch/lidar.launch.py` picks the driver by `LIDAR_TYPE`. It runs a `laser_filters` chain from `scan_raw` to `scan` (some apps read `/scan_raw`).
- **Launch convention:** vendor launch files use `OpaqueFunction` + `need_compile` path switching. Multi-robot setups use the namespaces `robot_1..3` with per-robot EKF yaml.
- Higher layers: `slam` (slam_toolbox / RTAB-Map), `navigation` (Nav2), `example` (OpenCV/MediaPipe/YOLO demos), `app` (phone-app features via rosbridge + web_video_server), `large_models*` (LLM/VLM agents, need API keys), `openclaw_controller`.
