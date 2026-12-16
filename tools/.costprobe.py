import sys, math, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

pts = [(1.856,-3.002)]
if len(sys.argv)>1:
    for a in sys.argv[1:]:
        x,y = a.split(','); pts.append((float(x),float(y)))

class P(Node):
    def __init__(self):
        super().__init__('costprobe')
        self.msg=None
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.cb, 10)
    def cb(self,m):
        if self.msg is None: self.msg=m

rclpy.init(); n=P()
t=time.time()
while rclpy.ok() and n.msg is None and time.time()-t<15:
    rclpy.spin_once(n, timeout_sec=0.5)
m=n.msg
if m is None:
    print("no costmap"); raise SystemExit
print("costmap", m.info.width,"x",m.info.height, "res",m.info.resolution, "origin", m.info.origin.position.x, m.info.origin.position.y, "frame", m.header.frame_id)
w,h,res,ox,oy=m.info.width,m.info.height,m.info.resolution,m.info.origin.position.x,m.info.origin.position.y
for x,y in pts:
    c=int((x-ox)/res); r=int((y-oy)/res)
    v=m.data[r*w+c] if 0<=c<w and 0<=r<h else None
    print(f"({x:.3f},{y:.3f}) cell=({c},{r}) cost={v}")
rclpy.shutdown()
