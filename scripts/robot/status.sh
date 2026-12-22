source /opt/ros/humble/setup.bash 2>/dev/null; source ~/ros2_ws/install/setup.bash 2>/dev/null
echo "explorer: $(pgrep -fc lib/explore_lite/explore) | battery: $(timeout 4 ros2 topic echo --once /ros_robot_controller/battery 2>/dev/null | grep -oE '[0-9]+' | head -1) mV"
grep -vE "^\s*$" /tmp/explorer.log | sed 's/\x1b\[[0-9;]*m//g; s/^\[INFO\] \[[0-9.]*\] //' | tail -${1:-6} | cut -c1-150
grep -E "Reached|Goal (succeeded|was aborted|failed)|Failed|aborted|collision|Collision|stuck|recover" /tmp/explore.log | sed 's/\x1b\[[0-9;]*m//g' | tail -3 | cut -c1-150
(timeout 6 ros2 run tf2_ros tf2_echo map base_footprint 2>&1 | grep -m1 Translation | sed 's/^/pos /') &
(timeout 6 ros2 topic echo --once /map 2>/dev/null | python3 -c "
import sys,re
t=sys.stdin.read(); w=int(re.search(r'width: (\d+)',t).group(1)); h=int(re.search(r'height: (\d+)',t).group(1))
d=[int(x) for x in re.findall(r'-?\d+',t.split('data:')[1])]
known=sum(1 for v in d if v!=-1); print('map %.1fx%.1f m, explored area %.1f m2'%(w*0.05,h*0.05,known*0.0025))" 2>/dev/null) &
wait
