import rclpy, time, math
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt16
from visualization_msgs.msg import MarkerArray
rclpy.init(); n=Node('status_peek'); r={}
tl=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid,'/map',lambda m:r.__setitem__('map',m),tl)
n.create_subscription(Odometry,'/odom',lambda m:r.__setitem__('odom',m),5)
n.create_subscription(Twist,'/cmd_vel',lambda m:r.setdefault('cmd',[]).append(m),10)
n.create_subscription(UInt16,'/ros_robot_controller/battery',lambda m:r.__setitem__('bat',m.data),5)
n.create_subscription(MarkerArray,'/explore/frontiers',lambda m:r.__setitem__('fr',m),5)
t=time.time()
while time.time()-t<4: rclpy.spin_once(n,timeout_sec=0.2)
if 'map' in r:
    m=r['map']; d=m.data; free=sum(1 for v in d if v==0); occ=sum(1 for v in d if v>50); a=m.info.resolution**2
    print('map %.1f x %.1f m | free floor mapped %.1f m2 | walls/obstacles %d cells'%(m.info.width*m.info.resolution,m.info.height*m.info.resolution,free*a,occ))
if 'odom' in r:
    o=r['odom'].twist.twist; print('speed now %.2f m/s, turn %.2f rad/s'%(math.hypot(o.linear.x,o.linear.y),o.angular.z))
c=r.get('cmd',[]); print('nav drive commands in 4 s: %d%s'%(len(c), ' (last v=%.2f w=%.2f)'%(c[-1].linear.x,c[-1].angular.z) if c else ''))
if 'fr' in r: print('frontier markers:',len([x for x in r['fr'].markers if x.action==0]))
print('battery %s mV'%r.get('bat','?'))
