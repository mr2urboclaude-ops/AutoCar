source /opt/ros/humble/setup.bash; cd ~/ros2_ws/src/slam/maps
N=${1:-home_explore}; timeout 30 ros2 run nav2_map_server map_saver_cli -f "$N" --ros-args -p map_subscribe_transient_local:=true 2>&1 | grep -E "Saving|saved|rror" ; ls -l "$N".pgm "$N".yaml
