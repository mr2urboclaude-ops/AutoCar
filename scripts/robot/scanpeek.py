import rclpy,time,math,sys
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n=Node('scan_peek'); r={}
for t in ('/scan','/scan_raw'): n.create_subscription(LaserScan,t,lambda m,t=t:r.__setitem__(t,m),qos_profile_sensor_data)
t0=time.time()
while len(r)<2 and time.time()-t0<5: rclpy.spin_once(n,timeout_sec=0.2)
for t,m in r.items():
    rs=m.ranges; valid=[x for x in rs if m.range_min<x<m.range_max]
    print(t,'frame',m.header.frame_id,'n',len(rs),'angle %.2f..%.2f'%(m.angle_min,m.angle_max),'range_min %.2f max %.1f'%(m.range_min,m.range_max),'valid %d%%'%(100*len(valid)/len(rs)), 'closest %.2f'%min(valid))
    secs=[]
    for k in range(8):
        lo=-math.pi+k*math.pi/4; vals=[x for i,x in enumerate(rs) if m.range_min<x<m.range_max and lo<= (m.angle_min+i*m.angle_increment+math.pi)%(2*math.pi)-math.pi <lo+math.pi/4]
        secs.append('%+4d°:%s'%(round(math.degrees(lo+math.pi/8)),'%.2f'%min(vals) if vals else ' -- '))
    print('   closest by direction:',' '.join(secs))
