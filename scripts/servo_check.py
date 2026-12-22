"""Read-only check of the arm bus servos (IDs 1-5, 10). Run ON the robot, after
sudo systemctl stop start_app_node.service. Moves nothing. Status -1 = servo silent."""
import sys,time,queue,struct,os
sys.path.insert(0,os.path.expanduser('~/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller'))
from ros_robot_controller_sdk import Board, PacketFunction
b=Board(); b.enable_reception(); time.sleep(1)
def rd(i,cmd,t=1.0):
    while not b.bus_servo_queue.empty(): b.bus_servo_queue.get_nowait()
    b.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO,[cmd,i])
    try: return bytes(b.bus_servo_queue.get(timeout=t))
    except queue.Empty: return None
def show(d,f):
    if d is None: return 'NO REPLY FROM BOARD'
    if len(d)<3: return 'short '+d.hex()
    ok=struct.unpack('b',d[2:3])[0]
    if ok!=0: return 'servo not answering (status %d, raw %s)'%(ok,d.hex())
    try: return struct.unpack(f,d[3:3+struct.calcsize(f)])[0]
    except Exception: return 'raw '+d.hex()
for _ in range(50):
    v=b.get_battery()
    if v: print('battery mV',v); break
    time.sleep(.1)
print('imu alive',b.get_imu() is not None)
for i in (1,2,3,4,5,10):
    print('servo',i,{n:show(rd(i,c),f) for n,c,f in (('id',0x12,'<B'),('pos',5,'<h'),('mV',7,'<H'),('temp',9,'<B'),('torque',0x0D,'<b'),('offset',0x22,'<b'))})
print('retry ids',{i:[show(rd(i,0x12),'<B') for _ in range(3)] for i in (1,2,3,4,5,10)})
print('broadcast id',show(rd(254,0x12),'<B'))
d=rd(0,0x40,12); print('hx scan raw',d.hex() if d else d)
