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

## Mapping, navigation & patrol (verified 2026-12-22)

All run on the robot after `sudo systemctl stop start_app_node.service`. Helpers live in `~/my_tools` (copied by `scripts/deploy.sh`).
Emergency stop: `bash ~/my_tools/stopall.sh keep` (stop driving, keep programs) or `bash ~/my_tools/stopall.sh` (stop everything).

1. **Explore & map:** `ros2 launch my_rosorin explore.launch.py` (source `~/third_party/explore_ws/install/setup.zsh` first). Save with `bash ~/my_tools/savemap.sh <name>`. Settings that stopped wall bumps: no reversing, no recovery moves, 0.18 m/s, 0.5 rad/s turning, real footprint, wider inflation.
2. **Navigate on a map:** `ros2 launch my_rosorin navigate.launch.py map:=home_map_2026-12-22`. AMCL starts at (0,0) = where the map was started; otherwise use RViz "2D Pose Estimate".
   - Saved maps: `home_map_2026-12-22` (house), `garage_map_2026-12-29_b` (garage, 36 m², best coverage), `garage_map_2026-12-29` (garage, sharper but smaller).
   - Garage patrol (2026-12-29): `navigate.launch.py map:=garage_map_2026-12-29_b`, then `auto_localize.py garage_map_2026-12-29_b --publish` (0.8 cm match), 4 stops, all reached. Detector right on close/clear objects (person 88%); false "people" at 44-57% from things hanging on walls, so raising conf to 0.5 is the next fix.
   - Don't pick the robot up during mapping: it can't feel being carried, so the map smears. Restart mapping from the new spot instead. If exploring stops early in a cluttered corner ("All frontiers traversed"), clear a ~45 cm gap or restart from a more open spot.
3. **RViz (shows in NoMachine):** `DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority rviz2 -d ~/my_tools/navigate.rviz` (Hiwonder's layout looked for `/robot_1/scan`; ours shows the LiDAR as yellow dots, top-down view).
   - Yellow dots on black walls = robot knows where it is. Green line = planned route, blue = next moves, red/purple bands = keep-out zone around walls, cyan square = live local view.
   - 2D Pose Estimate = "you are here"; Nav2 Goal = "go there".
4. **Patrol:** `ros2 run my_rosorin patrol` → click stops with RViz "Publish Point" (numbered dots appear) → `ros2 service call /patrol/start std_srvs/srv/Trigger` (also `/patrol/stop`, `/patrol/clear`; `-p loops:=0` = forever). Tested: 4 stops, all reached.
5. **Security patrol photos:** the patrol saves a camera photo at each stop to `~/patrol_photos/<start time>/` on the robot (`-p photos:=false` to turn off). Copy them to the laptop with `scripts/get_patrol_photos.sh` → `patrol_photos/` (git-ignored). RViz layout now has a Camera panel.
   - Patrol stop controls: `/patrol/clear` (forget all stops), `/patrol/undo` (remove the last, misclicked stop). Old RViz dots are erased when patrol starts.
   - **Object finder + voice (verified 2026-12-24):** at each stop the photo is run through YOLO26 nano (`~/third_party/yolo/yolo26/yolo26n.pt`, GPU) and the robot says e.g. "Stop two: I see a dog." with the offline sherpa-onnx `vits-ljs` English voice on the USB speaker (`paplay`, needs `XDG_RUNTIME_DIR=/run/user/1000` when started over SSH). A labelled copy is saved as `<photo>_objects.jpg`. Turn off with `-p detect:=false` / `-p speak:=false`. Code: `my_rosorin/vision_voice.py`.
   - Re-check saved photos: `ros2 run my_rosorin find_objects [folder] [--quiet]` (default: newest patrol run).
   - The voice lexicon has no digits, so `vision_voice.speakable()` spells numbers out. Nano model limits seen: a far-away black dog was called a cat; a close-up couch side was called a bed (45%). Ideas: `yolo26s.pt`, keep one label per overlapping box, raise confidence to 0.5.
6. **Find the robot on the map (auto-localize):** `python3 ~/my_tools/auto_localize.py home_map_2026-12-22 --publish` matches the live LiDAR to the map (about 6 s, moves nothing) and sets AMCL's pose. Tested: 2 cm average match.
7. **Movement test:** `ros2 run my_rosorin move_test --ros-args -p mode:=linear|angular` with `base.launch.py` running. Result: 1 m ≈ 100 cm, 360° ≈ 363° → no calibration needed.

Battery (3S): 12.6 V full, ~11 V half, charge at 10.5 V.
