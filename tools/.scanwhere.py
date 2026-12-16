import math, time
import numpy as np
from PIL import Image
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
MAP='fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm'
RES,OX,OY=0.02,-0.68,-3.84
img=np.array(Image.open(MAP).convert('L')); H,W=img.shape
occ=img<100
oy_,ox_=np.nonzero(occ)
px=OX+(ox_+0.5)*RES; py=OY+(H-oy_-0.5)*RES
CX,CY,ROT=3.553,-0.771,math.radians(12.40)
def cad(p):
    du=(p[:,0]-CX)*math.cos(ROT)+(p[:,1]-CY)*math.sin(ROT)
    dv=-(p[:,0]-CX)*math.sin(ROT)+(p[:,1]-CY)*math.cos(ROT)
    return 3.5+du, 2.1+dv
# 当前 AMCL 位姿
class P(Node):
    def __init__(s):
        super().__init__('sw'); s.scan=None; s.pose=None
        s.create_subscription(LaserScan,'/scan',s.cb,qos_profile_sensor_data)
        from geometry_msgs.msg import PoseWithCovarianceStamped
        s.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',s.cb2,10)
    def cb(s,m):
        if s.scan is None: s.scan=m
    def cb2(s,m):
        s.pose=m.pose.pose
rclpy.init(); n=P(); t=time.time()
while rclpy.ok() and n.scan is None and time.time()-t<12: rclpy.spin_once(n,timeout_sec=0.3)
s=n.scan
import sys
bx,by,yaw=float(sys.argv[1]),float(sys.argv[2]),math.radians(float(sys.argv[3]))
ang=s.angle_min+np.arange(len(s.ranges))*s.angle_increment
r=np.array(s.ranges); ok=(r>0.15)&(r<s.range_max*0.99)
# laser->base (0.1,0,0.1) yaw 158deg
def to_world(px_,py_):
    ly=math.radians(158.0)
    bx_=px_*math.cos(ly)-py_*math.sin(ly)+0.1
    by_=px_*math.sin(ly)+py_*math.cos(ly)
    wx=bx_*math.cos(yaw)-by_*math.sin(yaw)+bx
    wy=bx_*math.sin(yaw)+by_*math.cos(yaw)+by
    return wx,wy
pts=np.array([to_world(r[i]*math.cos(ang[i]), r[i]*math.sin(ang[i])) for i in np.nonzero(ok)[0]])
d=np.sqrt((pts[:,0][:,None]-px[None,:])**2+(pts[:,1][:,None]-py[None,:])**2)
near=d.min(axis=1); idx=d.argmin(axis=1)
cu,cv=cad(pts)
inside=(np.abs(cu-3.5)<3.3)&(np.abs(cv-2.1)<1.9)
print("位姿 base=(%.2f,%.2f) yaw=%.1f°"%(bx,by,math.degrees(yaw)))
print("点数 %d, 到最近占用像素: 中位 %.3f m, p90 %.3f"%(len(pts),np.median(near),np.percentile(near,90)))
print("命中点落在场地内部的个数:", int(inside.sum()))
for i in np.argsort(-near)[:5]:
    print("  偏差大: %.3f m at map(%.2f,%.2f) cad(%.2f,%.2f)"%(near[i],pts[i,0],pts[i,1],cu[i],cv[i]))
