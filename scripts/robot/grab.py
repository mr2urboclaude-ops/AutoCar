import rclpy,sys,time,numpy as np,cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
topic=sys.argv[1]; out=sys.argv[2]; got={}
rclpy.init(); n=Node('grab')
def cb(m):
    if got: return
    a=np.frombuffer(m.data,np.uint8)
    if m.encoding in('rgb8','bgr8'): img=a.reshape(m.height,m.width,3); img=cv2.cvtColor(img,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else img
    elif m.encoding in('16UC1','mono16'):
        d=np.frombuffer(m.data,np.uint16).reshape(m.height,m.width).astype(np.float32); v=d[d>0]
        print('depth mm: median %.0f, valid %.0f%%'%(np.median(v) if v.size else 0,100*v.size/d.size))
        img=cv2.applyColorMap(cv2.convertScaleAbs(d,alpha=255/3000),cv2.COLORMAP_JET); img[d==0]=0
    else: print('encoding',m.encoding); img=a.reshape(m.height,-1)
    cv2.imwrite(out,img); got[1]=1; print(topic,m.width,'x',m.height,m.encoding)
n.create_subscription(Image,topic,cb,qos_profile_sensor_data)
t=time.time()
while not got and time.time()-t<10: rclpy.spin_once(n,timeout_sec=0.5)
if not got: print(topic,'NO FRAME in 10s')
