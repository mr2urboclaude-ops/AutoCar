# Safe stop for the exploration stack: stop the explorer, cancel Nav2 goals,
# command zero speed (the motor board keeps the LAST speed otherwise), then shut down.
source /opt/ros/humble/setup.bash 2>/dev/null; source ~/ros2_ws/install/setup.bash 2>/dev/null
pkill -INT -f "lib/explore_lite/explore"
timeout 8 ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}" >/dev/null 2>&1 &
for i in 1 2 3; do
  timeout 3 ros2 topic pub --once /controller/cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1 &
  timeout 3 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1 &
  timeout 3 ros2 topic pub --once /ros_robot_controller/set_motor ros_robot_controller_msgs/msg/MotorsState "{data: [{id: 1, rps: 0.0}, {id: 2, rps: 0.0}, {id: 3, rps: 0.0}, {id: 4, rps: 0.0}]}" >/dev/null 2>&1 &
  wait
done
echo "zero speed sent"
[ "$1" = "keep" ] && exit 0      # 'keep' = only stop driving, leave mapping running
pkill -INT -f "explore.launch.py"; sleep 6
PAT="aurora930_node|apply_calib|imu_filter_madgwick|joint_state_publisher|robot_state_publisher|ros_robot_controller/lib|lib/controller/odom_publisher|ekf_node|lib/servo_controller|sclidar|scan_to_scan_filter|joystick_control|lib/controller/init_pose|slam_toolbox|component_container_isolated|lib/explore_lite|static_transform_publisher"
pkill -INT -f "$PAT"; sleep 4; pkill -TERM -f "$PAT"; sleep 2; pkill -KILL -f "$PAT"; sleep 1
echo "left: $(pgrep -fc "$PAT")"
