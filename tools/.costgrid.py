import sys, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
x,y=float(sys.argv[1]),float(sys.argv[2])
class P(Node):
    def __init__(self):
        super().__init__('costgrid'); self.msg=None
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.cb,10)
    def cb(self,m):
        if self.msg is None: self.msg=m
rclpy.init(); n=P(); t=time.time()
while rclpy.ok() and n.msg is None and time.time()-t<15: rclpy.spin_once(n,timeout_sec=0.5)
m=n.msg; w,h,res,ox,oy=m.info.width,m.info.height,m.info.resolution,m.info.origin.position.x,m.info.origin.position.y
c0=int((x-ox)/res); r0=int((y-oy)/res)
print(f"start cell ({c0},{r0}) cost={m.data[r0*w+c0]}")
print("legend: '.'<50  '+'<90  '#'<100  'X'=100  ' '=unknown")
for r in range(r0+8,r0-9,-1):
    line=""
    for c in range(c0-14,c0+15):
        v=m.data[r*w+c]
        line += " " if v<0 else ("." if v<50 else ("+" if v<90 else ("#" if v<100 else "X")))
    print(f"{r:3d} {line}")
rclpy.shutdown()
