"""从 fishbot_map.pgm 生成"导航版"：挡板保留为障碍，场内地面标线/岛屿改为可通行。
地面标线雷达看不到（实车扫描证实），把它们当障碍只会让规划器在车道里寸步难行。"""
import math
import numpy as np
from PIL import Image

SRC='fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm'
DST='fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map_nav.pgm'
RES,OX,OY=0.02,-0.68,-3.84
CX,CY,ROT=3.553,-0.771,math.radians(12.40)
# 挡板中心线半尺寸 7.366/2, 4.326/2；板厚 0.10 => 内侧 3.583, 2.063
HALF_U=(7.366-0.10)/2; HALF_V=(4.326-0.10)/2

img=np.array(Image.open(SRC).convert('L')); H,W=img.shape
out=img.copy()
xs=OX+(np.arange(W)+0.5)*RES; ys=OY+(H-(np.arange(H)+0.5))*RES
gx,gy=np.meshgrid(xs,ys)
du=(gx-CX)*math.cos(ROT)+(gy-CY)*math.sin(ROT)
dv=-(gx-CX)*math.sin(ROT)+(gy-CY)*math.cos(ROT)
inside=(np.abs(du)<HALF_U-0.01)&(np.abs(dv)<HALF_V-0.01)
paint=inside&(img<100)
unk_in=inside&(img>=100)&(img<250)
out[paint]=254
out[unk_in]=254
Image.fromarray(out).save(DST)
print("场内标线像素改可通行:", int(paint.sum()), " 场内 unknown 改可通行:", int(unk_in.sum()))
print("剩余 occupied:", int((out<100).sum()), " free:", int((out>250).sum()), " unknown:", int(((out>=100)&(out<=250)).sum()))
open(DST.replace('.pgm','.yaml'),'w').write(
"image: fishbot_map_nav.pgm\nmode: trinary\nresolution: 0.0200\norigin: [-0.6800, -3.8400, 0.0000]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
print("saved", DST)
