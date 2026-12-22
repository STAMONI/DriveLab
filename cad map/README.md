# 车道平面图 → ROS 2 / Nav2 静态地图

把 `车道平面图.dxf`（CAD 车道平面图，AutoCAD 2018，尺寸单位 cm）转换为 ROS 2 / Nav2
可直接读取的**静态栅格地图**（`PGM` + `YAML`，nav2_map_server / map_server 标准格式），
并附带转换脚本、预览图和可编译的 ROS 2 包。

- 场地实际尺寸：**7.00 m × 4.20 m**（图上 700 × 420 cm，A3 1:20）
- 地图分辨率：**0.02 m/px**（1 像素 = 2 cm；图幅 360 × 220 px）
- 栅格语义：`free=254`、`occupied=0`、`unknown=205`（`mode: trinary`）
- 车道线：默认已画入主图（虚线，1 px），`--no-lanes` 可关闭
- 停车位：默认已画入主图（PARKING_LINE，1 px），`--no-parking` 可关闭；车位按 CAD 闭合轮廓绘制，
  因此 6 个车位内部是**独立的 free 小区域**（图上可见，但全局规划不会进入），详见 §8 第 4 条
- 已验证：nav2_map_server 生命周期 `active`、`/map` 元数据与 YAML 一致、map_saver 回读逐像素一致

![CAD 与栅格地图对照](preview/cad_vs_map.png)

---

## 1. 目录结构

```
map/                            # 本目录（ROS 2 包名仍为 lane_map_ros2）
├── 车道平面图.dxf               # 源 CAD 图（转换脚本的输入，可替换）
├── maps/
│   ├── lane_map.pgm            # 导航底图：可通行/障碍/未知 + 车道线虚线 + 停车位线（推荐给 nav2 用）
│   ├── lane_map.yaml
│   ├── lane_map_markings.pgm   # 全部标线版本（车道线/斑马线/停车位/停止线/箭头）
│   └── lane_map_markings.yaml
├── launch/
│   └── lane_map.launch.py      # 启动 nav2_map_server + lifecycle_manager（自动激活）
├── scripts/
│   ├── dxf_to_ros2_map.py      # DXF → PGM+YAML 转换器（可重跑、可调参数）
│   ├── make_previews.py        # 生成 preview/ 下的预览图
│   └── check_map_msg.py        # 订阅 /map 校验元数据与占比（rclpy）
├── preview/                    # 预览图（CAD 原图 / 两种栅格结果 / 对照图）
├── package.xml                 # ROS 2 包（ament_cmake，format 3）
├── CMakeLists.txt
└── README.md
```

---

## 2. 地图规格

| 项目 | 值 |
|---|---|
| 场地实际尺寸 | 7.00 m × 4.20 m |
| 图幅（含留白） | 7.20 m × 4.40 m（四周各 0.10 m 灰边） |
| 图像尺寸 | 360 × 220 px |
| `resolution` | 0.0200 m/px |
| `origin` | `[-0.100, -0.100, 0.0]`（图幅左下角在 map 坐标系的位置） |
| `frame_id` | `map` |
| `mode` / `negate` | `trinary` / `0` |
| `occupied_thresh` / `free_thresh` | `0.65` / `0.196` |
| 像素值 | `0`=occupied、`254`=free、`205`=unknown（PGM 二进制 P5） |
| 占比（lane_map） | free 61.42% / occupied 17.42% / unknown 21.16% |
| 占比（markings） | free 58.02% / occupied 20.82% / unknown 21.16% |

### 为什么 `free_thresh` 是 0.196 而不是默认 0.25

map_server 读入 PGM 时按 `occ = (255 - 像素值)/255` 计算占用概率，再与阈值比较：

- `254` → `occ≈0.004` < 0.196 → **free**
- `0`   → `occ=1.0` > 0.65 → **occupied**
- `205` → `occ≈0.19608`，略大于 0.196 → **unknown**

如果沿用默认 `free_thresh: 0.25`，205 会被判成 free，场地外和足球场区域就变成可通行。
所以两个 YAML 都显式写了 `free_thresh: 0.196`。

> ⚠️ 用 `ros2 run nav2_map_server map_saver_cli` 另存地图时，它写出的 YAML 默认
> `free_thresh: 0.25`，再次加载会丢失 unknown 语义。若必须用 map_saver 重存，
> 请加 `--free 0.196`（nav2 Humble 的 map_saver_cli 用 `--free`，不是 yaml 里的 `--free_th`；
> 或保留本目录的 YAML 只替换 PGM）。

### 几何校验（已做）

- **外墙闭合**：从图幅角点对非障碍像素做 4 连通/8 连通洪泛，只到达 16757 px（= unknown 像素），
  室内 free 区域（3.20, 2.30 等）均不可达 → 外墙无栅格缺口，规划不会“漏出”场地。
- **可通行区连通**：主可通行区共 **45936 px**（从中央车道 (3.20, 2.30) 出发 4 连通可达）。
  另有 **6 个被停车位轮廓围住的 free 小区域**（840/479/476/304×3 px，合计 2707 px，
  对应“接驳车位”1 格 + “停车与接驳区”2 格 + 右侧车位 3 格），它们被 CAD 里的闭合车位线包住，
  与主车道不连通——这是忠实还原图纸的结果，不是栅格缺口。
- **车道线不切断车道**：车道线是**虚线**（CAD 里已拆成 21 cm 线段 + 12 cm 间隙），
  加入后主可通行区仍是单一连通分量。
- 5 个岛（ROAD_EDGE 内圈）全部为 occupied；底部凹口（足球场）为 unknown。

---

## 3. 坐标约定（重要）

- DXF 图纸单位是 **cm**（`$INSUNITS=5`，图签“尺寸单位 cm”）。
- 地图单位是 **m**，换算：`x_ros = x_cad / 100`，`y_ros = y_cad / 100`。
- `origin = (-0.10, -0.10)` 取的是场地包围盒左下角再外扩 0.10 m，所以：

  **在 CAD 图纸上量到的坐标（cm）除以 100，就是 map 坐标系下的坐标（m），y 轴方向一致、无需翻转。**

- 场地包围盒在 map 坐标系中为 `x ∈ [0, 7]`、`y ∈ [0, 4.2]`。

### 常用目标点（已用 PGM 逐点核对为 free）

| 位置 | CAD (cm) | map (m) |
|---|---|---|
| 中央横向车道 | (320, 230) | (3.20, 2.30) |
| 取货点 A 旁竖向车道 | (210, 275) | (2.10, 2.75) |
| 障碍训练区右侧车道 | (425, 265) | (4.25, 2.65) |
| 送货点 D 前车道 | (210, 130) | (2.10, 1.30) |
| 顶部车道（停车区前） | (320, 355) | (3.20, 3.55) |
| 左侧环道 | (42, 230) | (0.42, 2.30) |
| 右侧环道 | (660, 230) | (6.60, 2.30) |

> 表中坐标都已用 PGM 逐点核对为 free 且与主可通行区连通。注意车道线是 1 px 宽的线，
> 恰好在线上（例如 x=215 的短竖虚线、y=330 的横向虚线）会读到 occupied，设目标点时
> 横向偏开 5 cm 即可。

取货点 A / 障碍训练区 / 送货点 B / 轮滑场地 / 送货点 D 五个**岛内部是 occupied**，
导航目标要设在岛旁边的车道上（机器人停在岛边取/放货）。“接驳车位”“停车与接驳区”
三个车位内部虽然画成 free，但被车位线闭合包围（见 §8 第 4 条），不能作为导航目标。

---

## 4. 用法 A：单独启动 map_server 快速验证（不编译）

```bash
source /opt/ros/humble/setup.bash
ros2 launch /home/lzt/project/map/launch/lane_map.launch.py
# 可选参数：
#   map:=/绝对路径/xxx.yaml   换地图（默认 maps/lane_map.yaml）
#   use_sim_time:=true
#   autostart:=false          只启动，不自动 configure/activate
```

另开终端检查：

```bash
source /opt/ros/humble/setup.bash
ros2 lifecycle get /map_server        # 期望 active [3]
/usr/bin/python3 /home/lzt/project/map/scripts/check_map_msg.py
# [OK] frame_id='map'  size=360 x 220 px  resolution=0.0200 m/px
#      origin=(-0.1000, -0.1000) ...
```

RViz2 里看地图：

```bash
rviz2
# Fixed Frame 设为 map
# Add → By topic → /map → Map（Durability 选 Transient Local，QoS 才能收到 latched 地图）
```

> 说明：本机 `/home/lzt/.ros` 在沙箱里只读，若 `ros2 launch` 报
> `Failed opening file /home/lzt/.ros/log/...: Read-only file system`，
> 先 `export ROS_HOME=/tmp/ros_home ROS_LOG_DIR=/tmp/ros_home/log` 再启动
> （或指向任意可写目录）。

---

## 5. 用法 B：接入已有 Nav2（fishbot 工程）

本项目现成的 fishbot 导航包 `/home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2`
已经把 `map` 作为 launch 参数透传给 `nav2_bringup/bringup_launch.py`，所以**不用改任何配置**，
启动时覆盖地图即可：

```bash
source /opt/ros/humble/setup.bash
source /home/lzt/project/fishbot_v2_slam_ros2/install/setup.bash   # 若已编译
ros2 launch fishbot_nav2 fishbot_navigation.launch.py \
  map:=/home/lzt/project/map/maps/lane_map.yaml
```

如果希望把它设为默认地图，两种方式任选：

> 注：现在 `src/fishbot_nav2/maps/fishbot_map.yaml` 默认存放的已经是 §12 的**融合图**
> （SLAM 实测挡板 + CAD 车道内容），所以下面两种方式只在你**换另一张地图**时参考。

1) 复制到 fishbot 的 maps 目录并改 `launch/fishbot_navigation.launch.py` 顶部的
   `map_file_name = 'fishbot_map.yaml'`：

   ```bash
   cp /home/lzt/project/map/maps/lane_map.pgm \
      /home/lzt/project/map/maps/lane_map.yaml \
      /home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/
   ```

2) 或改 `params/fishbot_nav2.yaml` 里 `map_server.ros__parameters.yaml_filename`
   （当前是空字符串，由 launch 的 `map` 参数覆盖）。

### 关于分辨率与 costmap

Nav2 Humble 的 `nav2_costmap_2d::StaticLayer` 在收到静态地图时，如果
size / resolution / origin 与当前 global costmap 不一致，会自动
`master->resizeMap(...)` 把 costmap 调整成静态地图的分辨率
（`nav2_costmap_2d/plugins/static_layer.cpp`，Humble 分支 189–221 行）。
所以本图 0.02 m/px 和默认 global_costmap 0.05 不冲突，**不需要改 nav2 配置**；
fishbot 的 `track_unknown_space: true` 也会保留，unknown（场地外）不会被当成可通行。

---

## 6. 用法 C：作为 ROS 2 包 colcon 编译

把本目录（`map/`，ROS 2 包名 `lane_map_ros2`）放进任意工作空间的 `src/`：

```bash
export PATH=/usr/bin:$PATH          # 关键：避免 CMake 选到 miniconda 的 python3
source /opt/ros/humble/setup.bash
cd ~/your_ws
colcon build --packages-select lane_map_ros2 --symlink-install
source install/setup.bash
ros2 launch lane_map_ros2 lane_map.launch.py
```

> **本机注意事项**：`PATH` 中 miniconda 的 `python3`（3.13）在 `/usr/bin/python3`（3.10）之前，
> colcon/CMake 默认会选 miniconda 的 python，导致 `No module named 'catkin_pkg'`。
> 编译前 `export PATH=/usr/bin:$PATH` 即可。`ros2 run` 执行本包 python 脚本时同理，
> 用 `/usr/bin/python3 scripts/check_map_msg.py` 显式指定解释器。

---

## 7. 重新生成 / 调参

转换脚本无 ROS 依赖，只需要 `ezdxf` + `numpy` + `Pillow`。本机依赖已装在
`/home/lzt/project/.map_pylibs`（ezdxf 1.4.5），用带 numpy/Pillow 的 python 运行：

```bash
cd /home/lzt/project/map
PYTHONPATH=/home/lzt/project/.map_pylibs \
/home/lzt/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3 \
  scripts/dxf_to_ros2_map.py /home/lzt/project/map/车道平面图.dxf \
  -o maps --name lane_map --res 0.02 --margin 0.10 \
  --edge-width 0.04 --islands filled --outside unknown \
  --lanes --lane-width 0.02 --parking --parking-width 0.02 --markings
```

在其它机器上只要 `pip install ezdxf numpy pillow`，用普通 `python3` 执行同一命令即可。

### 参数说明

| 参数 | 默认 | 说明 |
|---|---|---|
| `--res` | 0.02 | 分辨率 m/px。0.02 能保住 4 cm 宽的墙/标线；0.05 图更小更轻（144×88 px），4 cm 线会变 1 px |
| `--margin` | 0.10 | 场地外留白（m），即图幅四周灰边宽度，同时决定 origin |
| `--edge-width` | 0.04 | 道路边界墙的栅格厚度（m），只向场内扩，不侵占车道 |
| `--lanes` / `--no-lanes` | 开 | 是否把**车道线**（LANE_LINE，虚线）画进主图；`--no-lanes` 得到不含车道线的图 |
| `--lane-width` | 0.02 | 车道线栅格宽度（m），默认 1 px；想更醒目可设 0.04 |
| `--parking` / `--no-parking` | 开 | 是否把**停车位线**（PARKING_LINE）画进主图；`--no-parking` 时车位不画线、与车道保持连通 |
| `--parking-width` | 0.02 | 停车位线栅格宽度（m），默认 1 px；原图线宽 0.8 cm |
| `--marking-width` | 0.04 | 标线栅格宽度（m），仅 `--markings` 时生效 |
| `--islands` | filled | `filled`=岛整块 occupied；`outline`=只画岛轮廓；`free`=岛内可通行 |
| `--outside` | unknown | 场地外：`unknown`（灰，默认）/`occupied`（黑，明确禁区）/`free`（白） |
| `--markings` | 关 | 额外输出 `*_markings.pgm/yaml`（叠加全部标线：车道线/斑马线/停止线/箭头/车位线） |
| `--supersample` | 4 | 超采样倍数，越大边缘越平滑、越慢 |
| `--name` | lane_map | 输出文件名前缀 |

### 常见变体

```bash
# 更粗的地图（144×88 px，适合算力紧张）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_05 --res 0.05

# 不要车道线（车道线不参与规划时）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_clean --no-lanes

# 不要停车位线（车位与车道连通，但图上不画车位线）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_open --no-parking

# 停车位线画粗一点（4 cm，2 px）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_park_thick --parking-width 0.04

# 车道线画粗一点（4 cm，2 px），看得更清楚
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_thick --lane-width 0.04

# 场地外全部当作禁区（黑）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_wall --outside occupied

# 岛只画轮廓（岛内也当可通行）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map_outline --islands outline

# 只重生成导航底图（不加 --markings 就不会动 markings 版本）
... dxf_to_ros2_map.py 车道平面图.dxf -o maps --name lane_map
```

预览图（需要 matplotlib，`MPLCONFIGDIR` 脚本会自动处理）：

```bash
PYTHONPATH=/home/lzt/project/.map_pylibs \
/home/lzt/.dsh/dsh-runtimes/dsh-primary-runtime/dependencies/python/bin/python3 \
  scripts/make_previews.py /home/lzt/project/map/车道平面图.dxf
# 输出：preview/dxf_original.png、lane_map_preview.png、
#       lane_map_markings_preview.png、cad_vs_map.png
```

---

## 8. 地图语义与设计假设（可改）

1. **5 个岛整块填 occupied**：ROAD_EDGE 内圈是取货点 A / 障碍训练区 / 送货点 B /
   轮滑场地 / 送货点 D，属于不可通行的平台或功能区，机器人应绕行。
   如果实际是“可驶入的划线区域”，用 `--islands free` 或 `outline` 重新生成。
2. **场地外 = unknown**：底部中央的足球场凹口、场外的“充电点”“预留区”都不在地图
   可通行范围内；外墙连续闭合，规划不会越过。若希望明确标成禁区用 `--outside occupied`。
3. **车道线默认画入主图**：LANE_LINE 在 CAD 里是拆散的虚线段（21 cm 线 + 12 cm 间隙），
   按 0.02 m 线宽栅格化后呈虚线，用于表达车道；因为线是虚线，不会割裂主可通行区。
   如果不想让它参与规划（`inflation` 可能把虚线间隙填成障碍），用 `--no-lanes` 重新生成。
   斑马线、停止线、方向箭头仍只出现在 `lane_map_markings` 版本，
   该版本仅用于可视化/评审，不建议直接用于导航（箭头和停止线会被当成小障碍）。
4. **停车位线默认画入主图，且按 CAD 原样闭合**：PARKING_LINE 由 3 个闭合车位轮廓
   （“接驳车位”1 格、“停车与接驳区”2 格、右侧车位 3 格）、19 段入口虚线、2 条车位分隔线组成。
   闭合轮廓导致 6 个车位内部成为独立 free 小区域（合计 2707 px），与主车道不连通，
   **不能作为导航目标**；这是图纸本身的表达，不是栅格错误。
   - 若机器人需要驶入车位：把车位朝车道一侧开 8–10 cm 缺口后重新生成（改 CAD 或改脚本）；
   - 或先用 `--no-parking` 生成不画车位线的版本（车位与车道连通）；
   - 只想看车位线：用 `lane_map_markings`。
5. **车身尺寸与安全距离不在地图里**：0.04 m 只是边界线厚度。实际安全距离由 nav2
   `inflation_layer` 的 `robot_radius`/`inflation_radius` 控制；车道净宽 0.80 m，
   建议 `inflation_radius ≈ 0.15–0.20 m` 并确认机器人外廓 < 0.5 m。
6. **DXF 圆弧已展开**：`bulge` 用 `ezdxf.path` 按 0.1 cm 弦高展开；外边界四角为
   R=50 cm 圆角、岛四角 R=5 cm，栅格图里可见圆角与底部 U 形凹口。
7. **单位假设**：脚本把 1 CAD 单位当 1 cm（`$INSUNITS=5` + 图签）。若换一张单位不同的
   DXF，改 `scripts/dxf_to_ros2_map.py` 里 `/100.0` 的换算即可（cm→m 系数）。

---

## 9. 已验证记录

| 验证项 | 结果 |
|---|---|
| nav2_map_server 加载 | `Read map .../lane_map.pgm: 360 X 220 map @ 0.02 m/cell` |
| 生命周期 | `active [3]`；`autostart:=false` 时 `unconfigured [1]` |
| `/map` 元数据 | `frame_id=map`、`360×220`、`resolution=0.0200`、`origin=(-0.1000,-0.1000)` |
| `/map` 占比 | unknown 21.16% / free 61.42% / occupied 17.42%（含车道线 + 停车位线） |
| map_saver 回读 | 与原 PGM 逐像素比较 **0 差异**（两类地图元数据一致） |
| 外墙闭合 | 外部洪泛不可达任何 free 像素（4/8 连通均验证） |
| free 连通性 | 主可通行区 45936 px 单一 4 连通分量；另有 6 个车位内部 free 区（2707 px）被车位线闭合包围 |
| 车道线/停车位线 | 1 px 宽；虚线车道不切断车道，车位轮廓按 CAD 闭合 |
| colcon | `ament_cmake` 包可编译，install 空间 `ros2 launch lane_map_ros2 lane_map.launch.py` 正常 |

---

## 10. 依赖与版本

| 依赖 | 版本/说明 |
|---|---|
| ROS 2 | Humble（`/opt/ros/humble`） |
| nav2_map_server / nav2_lifecycle_manager | Humble 自带 |
| Python | 3.10（`/usr/bin/python3`） |
| ezdxf | 1.4.5（在 `/home/lzt/project/.map_pylibs`） |
| numpy / Pillow / matplotlib | 2.3.5 / 12.3.0 / 3.11.2 |

安装转换依赖（无 sudo 时）：

```bash
python3 -m pip install --target=/home/lzt/project/.map_pylibs ezdxf numpy pillow matplotlib
```

---

## 11. 常见问题

**Q：RViz 里地图一片灰/一片黑？**
A：① `/map` 的 Durability 要选 *Transient Local*（map_server 是 latched 发布）；
② 确认用的是 `mode: trinary` + `free_thresh: 0.196` 的 YAML，不要用 map_saver 默认阈值重存。

**Q：规划器不往某些车道走？**
A：检查 nav2 的 `inflation_radius`/`robot_radius` 是否把 0.80 m 车道吃掉了；
unknown 是否被 `track_unknown_space: false` 当成可通行（本图外墙闭合，也不会越界）。

**Q：想让“足球场”也能走 / 想让岛内可走？**
A：足球场在 ROAD_EDGE 围合范围外，属场地外区域 → 用 `--outside free` 或改 CAD 边界后重跑；
岛内可走 → `--islands free`。

**Q：能用 map_server 直接把这图当 SLAM 地图继续建图吗？**
A：不建议。这是 CAD 先验图，没有激光观测；做 SLAM 请用实际建图结果，或把它作为
AMCL 的先验地图（本图即为此用途）。

**Q：图幅四周为什么有一圈灰边？**
A：`--margin 0.10` 的留白，保证外墙不被裁切，也方便在 RViz 里看到边界全貌。
---

## 12. 融合真实挡板：SLAM 扫图（坐标基准）+ CAD 车道内容

真实场地是「一圈 SLAM 挡板 + 里面贴着车道线的场地」。2D 雷达只能扫到挡板，扫不到地面的
车道线，所以车道部分用 CAD 图提供**内容**；但**坐标一律以扫图为准**——挡板在 SLAM 里的
位置和朝向原样保留，CAD 只贡献场地内部的车道/岛屿/禁区。

| 项 | 值 |
|---|---|
| 脚本 | `scripts/merge_barrier_map.py` |
| 输入 | SLAM 扫描 `slam_raw/fishbot_map_slam_raw.yaml`（原始扫描，不进导航目录）+ CAD `maps/lane_map.yaml` |
| 输出 | `../src/fishbot_nav2/maps/fishbot_map.pgm|yaml`（导航用，目录里只留这两个文件）<br>可选：带标线版 `fishbot_map_markings.*`、预览图，需要时再生成（仅可视化） |
| 图幅 | 423 × 307 px @ 0.0200 m/px，`origin [-0.680, -3.840, 0]`，世界 x −0.68..7.78 / y −3.84..2.30 |
| 坐标系 | **SLAM 扫图系（map 系）**：挡板中心 (3.553, −0.771)，绕 z 轴 +12.40° |
| 挡板实测 | 中心线外廓 7.366 × 4.326 m，板宽 0.10~0.14 m（图上按 0.10 m 实墙） |
| CAD 场地 | 7.000 × 4.200 m，**1:1 旋转 +12.40° 贴入**，不缩放 |
| 场地→挡板内侧 | 左右各 13.3 cm、上下各 1.3 cm |
| 像素占比 | free 39.9% / occupied 14.8% / unknown 45.4%（unknown 主要是旋转外接矩形的四个角） |

融合规则：

1. 挡板取 SLAM 占用像素的**最大连通域**（环），投影锐度定正交角，四条边最小二乘、两两求交，
   得到中心线外廓与朝向（+12.40°）；
2. 输出坐标 = 扫图坐标。挡板按实测位置/朝向画 **0.10 m 实墙**，最后画，覆盖一切；
3. 挡板内先铺 free（那是真实地板）；CAD 图按挡板角度**反查贴入**（每个输出格都有值，不会出
   麻点），再正向补画占用像素（1 px 细线一根都不丢）；
4. CAD 里的未知区（足球场坑、圆角外侧）保持 unknown；挡板外全 unknown；
5. SLAM 图里挡板**外面**的杂物/拖影全部丢弃（否则 AMCL 会被假特征带偏）。

### 坐标换算（CAD 系 → map 系）

挡板转了 12.4°，所以原来 CAD 系里记的点要换算：

```python
import math
CX, CY, ROT = 3.553, -0.771, 12.40     # 挡板中心 / 朝向（实测）
FCX, FCY = 3.5, 2.1                    # CAD 场地中心（7.0/2, 4.2/2）
t = math.radians(ROT)

def cad2map(x, y):
    du, dv = x - FCX, y - FCY
    return CX + du * math.cos(t) - dv * math.sin(t), CY + du * math.sin(t) + dv * math.cos(t)
```

| CAD 系 (x, y) | map 系 (x, y) | 说明 |
|---|---|---|
| (2.10, 2.75) | (2.046, −0.437) | 取货点 |
| (3.20, 2.30) | (3.217, −0.640) | 取货点 |
| (4.25, 2.65) | (4.168, −0.073) | 取货点 |
| (2.10, 1.30) | (2.358, −1.853) | 取货点 |
| (3.20, 3.55) | (2.949, 0.581) | |
| (0.42, 2.30) | (0.502, −1.237) | |
| (6.60, 2.30) | (6.538, 0.090) | |
| (2.35, 1.95) | (2.462, −1.164) | |

脚本每次运行都会把这张表打出来。

### 重跑

```bash
cd <ws>/map
python3 scripts/merge_barrier_map.py \
    --slam slam_raw/fishbot_map_slam_raw.yaml \
    --cad  maps/lane_map.yaml \
    --out  ../src/fishbot_nav2/maps/fishbot_map.pgm \
    --wall 0.10 --preview preview/fishbot_map_preview.png \
    --overlay preview/fishbot_map_overlay.png
```

带车道标线的可视化版本（§8.3：只能看，不能导航）：

```bash
python3 scripts/merge_barrier_map.py \
    --slam slam_raw/fishbot_map_slam_raw.yaml \
    --cad  maps/lane_map_markings.yaml \
    --out  preview/fishbot_map_markings.pgm \
    --wall 0.10 --preview preview/fishbot_map_markings_preview.png
```

脚本自检并打印：挡板点云到拟合中心线偏差（中位 2.7 cm / p90 6.6 cm）、场地内与 CAD 逐格
一致率（99.8%）、图外洪泛能否进场地（不能）、常用目标点是否 free、图像素占比。

### 注意

- 挡板左右墙实测略不平行（±6 cm），图上按平均矩形画，AMCL 在两端可能差几厘米；
- 挡板与场地之间那圈 free 是真实地板，被 CAD 外墙封住，从场地内不可达；
- 场地是斜的（12.4°），外接矩形外的四个角是 unknown，属正常；
- 导航目录 `src/fishbot_nav2/maps/` 只保留 `fishbot_map.pgm|yaml` 两个文件；带标线版、预览/对比/
  叠加图都是按需生成的辅助产物，要看去 `preview/` 或按上面命令现生成；
- 原始扫描 `slam_raw/fishbot_map_slam_raw.pgm|yaml` 是重跑融合的**唯一输入**，别删；
  要换参数直接改命令行重跑即可。

### 装到车上 / 让导航用上这张图

导航默认加载的就是这张图：`fishbot_navigation.launch.py` 与 `lane_map_navigation.launch.py`
的默认 `map` 都是 `<share>/maps/fishbot_map.yaml`，而 `install/fishbot_nav2/share/fishbot_nav2/maps/*`
是指向 `src/fishbot_nav2/maps/*` 的软链接，所以**改完源码目录即生效，不用重编译**；
换了机器/非 symlink 安装时，把 `fishbot_map.pgm|yaml` 两个文件放进
`src/fishbot_nav2/maps/` 后 `colcon build`（或直接同步到 share 的 maps 目录）即可。

```bash
# 1) 底盘 + 雷达
ros2 launch fishbot_driver base_laser.launch.py
# 2) 导航（AMCL + Nav2），务必给初始位姿：机器人实际停在哪就填哪
ros2 launch fishbot_nav2 lane_map_navigation.launch.py \
    initial_x:=2.0 initial_y:=-0.4 initial_yaw:=0.0
# 3) 自检
ros2 topic echo /map --once --field info     # 423x307 @0.02 origin (-0.68,-3.84)
ros2 run tf2_ros tf2_echo map odom           # 应稳定、不跳
ros2 topic echo /amcl_pose --once            # 协方差 xy 应远小于 0.1
```

- **不要和建图同时跑**：`slam_launch.py`（slam_toolbox）也会发布 `map→odom`，与 AMCL 冲突。
- 场地内部没有实体特征（雷达只看得到四周挡板），矩形对 180° 旋转是对称的，
  冷启动若不给初始位姿，AMCL 可能收敛到转 180° 的位姿；固定起车点 + `initial_*` 或
  RViz 的 2D Pose Estimate 即可，`localization_refiner` 会自动补若干次 no-motion 更新。
- 换图后地图坐标系变了（原点 = 当时扫图起点），旧的、按 CAD 系记录的坐标点要按上面的
  `cad2map()` 换算。

## 13. 实车联调记录（2026-12-04）

第一次把车放进场地、用融合图跑 AMCL + Nav2 的过程记录，踩过的坑都写在这。

### 13.1 定位怎么对齐的

场地图内部没有实体特征，单帧雷达对场地矩形是 180° 对称的，所以**必须**给初始位姿。
推荐流程（激光位姿由点云拟合得到，再换算成 base_link 发 `/initialpose`）：

```bash
cd ~/project
# ① 抓一帧 /scan 拟合 laser_link 在 map 里的位姿（会给出两个镜像解，按实际停车位置选）
/usr/bin/python3 .pose_est.py --map fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.pgm \
    --res 0.02 --ox -0.68 --oy -3.84
# ② 换算成 base_link 并发布 /initialpose
/usr/bin/python3 .pose_init.py --x 4.250 --y 1.106 --yaw-deg 78.6
# ③ 复核：map->laser_link 应与 ② 的输入一致（±3 cm / ±0.3°）
ros2 run tf2_ros tf2_echo map laser_link
```

本次实测：laser_link (4.250, 1.106, 78.6°) ↔ base_link (4.232, 1.204, 280.6°)；
AMCL 收敛到 map->laser_link (4.221, 1.123, 78.4°)，用点云 chamfer 打分
**mean 1.5 cm、90% 光束 <5 cm** ⇒ 定位与地图一致。

**四元数符号坑**：`yaw=280.6°` 的 w 是负的（z=0.6388, w=-0.7694）。写成
`w=+0.7699`（=yaw 79.4°）时 AMCL 会收敛到“位置对、朝向反 160°”的错位姿，
打分 mean 0.49 m / 61% 光束 >15 cm —— 看图不一定看得出来，要用打分确认。

### 13.2 车不能停在停车位格子里

CAD 把顶部那排停车位画成**闭合的 free 岛**（见 §8），格子宽度约 0.4 m，比
`robot_radius 0.10 + inflation 0.25` 还窄——车一旦停在格子里，`planner_server`
从起点规划直接返回空路径（`ComputePathToPose` 状态 ABORTED、`poses: []`），Nav2 必挂。
**起车点要放在车道里**（离挡板 ≥0.5 m），挪车后按 13.1 重新给初始位姿。

自检方法（不需要让车动，纯粹测规划）：

```bash
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
"{start: {header: {frame_id: map}, pose: {position: {x: 2.462, y: -1.164}, orientation: {z: 0.0, w: 1.0}}},
  goal:  {header: {frame_id: map}, pose: {position: {x: 6.538, y: 0.090},  orientation: {z: 0.0, w: 1.0}}},
  use_start: true, planner_id: ''}"
```
`poses` 有一长串就是通；`poses: []` + ABORTED 就是起/终点落在了不可达格子里。

### 13.3 启动顺序（实车）

```bash
# 终端 1：底盘 + 雷达（占 UDP 8888）
ros2 launch fishbot_driver base_laser.launch.py
# 终端 2：导航（含 tf_pub、AMCL、Nav2、RViz）
ros2 launch fishbot_nav2 lane_map_navigation.launch.py \
    initial_x:=4.232 initial_y:=1.204 initial_yaw:=4.8974   # 弧度
```

注意：`lane_map_navigation.launch.py` 走 Nav2 官方的组合式容器
（`component_container_isolated`），本次联调期间它被外部 `SIGKILL` 过几次
（`map_server` exit code -9，非 OOM）。若遇到，改用非组合式：

```bash
ros2 launch nav2_bringup bringup_launch.py \
  map:=$PWD/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map.yaml \
  params_file:=$PWD/fishbot_v2_slam_ros2/src/fishbot_nav2/params/fishbot_nav2.yaml \
  use_sim_time:=False autostart:=True use_composition:=False
ros2 run fishbot_bringup tf_pub --ros-args -p laser_yaw_deg:=158.0
```

重启前务必确认旧进程清零，否则同名节点重复会出现
`SERVER map_server IS DOWN`、`load_node timeout` 等假故障：

```bash
pgrep -af "base_driver|nav2_|amcl|map_server|bt_navigator|controller_server|planner_server|lifecycle_manager|tf_pub|rviz2"
```

## 14. 实车跑通 Nav2：底盘补丁 + 导航地图（2026-12-04 晚）

### 14.1 底盘"收到指令不动"的两个原因

**(a) nav2 的空闲零速在抢 `/cmd_vel`。** Humble 的 `nav2_bringup` 把
`velocity_smoother` 输出重映射到 `/cmd_vel`，空闲时 20 Hz 持续发 0；同时
`behavior_server` 也有 5 个 publisher。手动 `ros2 topic pub /cmd_vel` 会被它们的 0 覆盖。
验证：把 nav2 全杀后再发 `linear.x=0.15`，`/odom` 立刻走 0.26 m。

**(b) 驱动的 twist 包残留轮速字段（真正的 bug）。** `fishbot_driver/base_driver.py`
的 `_write_twist()` 只填 `linear_x/linear_y/angular_z`，结构里另外 4 个 float32 轮速字段
保留上一次的值。底盘固件在轮速字段非零时**优先按轮速执行**，于是：
`angular.z=0.6` 被解释成直线（位置平移 0.285 m、yaw 只变 1°），Nav2 一转弯就"原地平移"，
`distance_remaining` 不再下降 → 目标 ABORTED。

已打补丁（重新 `colcon build --packages-select fishbot_driver` 生效）：

```python
# _write_twist() 末尾：清掉残留轮速，否则固件按轮速走
for field in WHEEL_SPEED_FIELDS:
    setattr(self.robot_proto.twist, field, 0.0)
# wheel_speed_targets_callback() 末尾：两个入口互斥，各自权威
self.robot_proto.twist.linear_x = 0.0
self.robot_proto.twist.linear_y = 0.0
self.robot_proto.twist.angular_z = 0.0
```

补丁后实测：`linear.x=0.15` 只走直线；`angular.z=0.6` 只原地转（位置不动、yaw 变 18°）。

### 14.2 为什么需要一张"导航版"地图

场内那些黑色岛屿、车道虚线、停车位格，是**画在地面上的**，2D 雷达根本看不见
（实测：车在场地中央时最近回波 1.99 m，全是四周围挡）。但把它们当障碍画进栅格图后，
`robot_radius 0.10` 的内切膨胀会把车道糊满 `cost=90~99`，NavFn 在密集标线处
`failed to create plan`（同一个目标点 (6.538,0.090)：用带标线的图 ABORTED，
换"只留挡板"的图 SUCCEEDED）。

`src/fishbot_nav2/maps/fishbot_map_nav.pgm|yaml`：把挡板内圈的地面标线全部改成可通行
（12920 px），挡板保留为障碍。几何、origin、分辨率与 `fishbot_map.pgm` 完全一致，
AMCL 的激光匹配不受影响（激光本来只看得到挡板）。

| 文件 | 用途 |
|---|---|
| `fishbot_map.pgm|yaml` | 带车道标线，**看**好看，规划会在标线密集处失败 |
| `fishbot_map_nav.pgm|yaml` | 只留挡板，**跑导航用这张** |
| `fishbot_map_markings.pgm|yaml` | 带箭头/停止线，仅可视化 |

### 14.3 实测结果（导航版地图 + 补丁后）

| 目标 (map) | 结果 | 终点误差 |
|---|---|---|
| (3.217, −0.640) | SUCCEEDED | 4.6 cm |
| (2.462, −1.164) | SUCCEEDED | 3.9 cm |
| (6.538, 0.090) | SUCCEEDED | 3.6 cm |
| (4.167, −0.073) | SUCCEEDED | 2.0 cm |
| (2.451, −1.168) | SUCCEEDED | 1.2 cm |
| (2.076, −0.448) | SUCCEEDED | 3.2 cm |

连续 5 个目标全部走通，AMCL 协方差 xy 0.0107/0.0063（std ≈ 0.1 m）。
定位精度取决于初始位姿：**单帧雷达对矩形挡板有 180° 镜像二义，必须人工选解**（§13.1）。

### 14.4 一条龙启动（实车）

```bash
cd ~/project/fishbot_v2_slam_ros2
source /opt/ros/humble/setup.bash && source install/setup.bash
export ROS_LOCALHOST_ONLY=1 && ros2 daemon stop

# 终端 1：底盘 + 雷达
ros2 launch fishbot_driver base_laser.launch.py
# 终端 2：导航（用导航版地图）
ros2 launch nav2_bringup bringup_launch.py \
  map:=$PWD/src/fishbot_nav2/maps/fishbot_map_nav.yaml \
  params_file:=$PWD/src/fishbot_nav2/params/fishbot_nav2.yaml \
  use_sim_time:=False autostart:=True use_composition:=False
# 终端 3：把 base_link->laser_link 补上（nav2_bringup 不带我们的 tf_pub）
ros2 run fishbot_bringup tf_pub --ros-args -p laser_yaw_deg:=158.0
# 终端 4：给初始位姿（先跑 .pose_est 选解，再 .pose_init）
/usr/bin/python3 ~/project/.pose_est.py --map $PWD/src/fishbot_nav2/maps/fishbot_map_nav.pgm --res 0.02 --ox -0.68 --oy -3.84
/usr/bin/python3 ~/project/.pose_init.py --x <laser_x> --y <laser_y> --yaw-deg <laser_yaw> --cov 0.02
```

### 14.5 定位会偏多少（实测）

场地内部**没有任何几何特征**，雷达只能看到四面板子墙，所以 AMCL 在行驶中会慢慢发散：

| 时刻 | xy 协方差 | 与点云拟合的偏差 |
|---|---|---|
| 刚发完初始位姿 | 0.010 / 0.002（std 0.10/0.05 m） | 5 cm / 1° |
| 连跑 5 个目标后 | 0.276 / 0.072（std 0.52/0.27 m） | **37 cm** |
| 再发一次初始位姿 | 0.010/0.002 | 5 cm |

结论：**导航能跑通，但不要指望几分钟后还保持厘米级**。做法：

1. 每次开跑前把车推到固定起点，重跑 `.pose_init.py`（或 RViz 的 2D Pose Estimate）；
2. 连跑多个目标时，每 2~3 分钟（或每 4~5 个目标）补发一次初始位姿；
3. 要长期稳定，就在场地里贴 2~3 个 aruco 标记，用 `aruco_ros`/`tf` 定点重定位
   （仓库 `fishbot_auto_dock` 已经在用 aruco，加一个 fixed marker 即可）;
4. 日志里 416 条 `Message Filter dropping message: frame 'laser_link' ... timestamp earlier
   than all the data in the transform cache`：扫描时间戳比 TF 缓存早约 0.3 s，
   属于驱动/时钟延迟，AMCL 大部分帧仍然用上了，但它会加剧上面的发散。

---

## 15. 沿车道行驶：航点路线

需求：场内所有黑色块都是**地面标线**（漆上去的，车轮可以压），所以它们不该当障碍；
但"沿车道走"是**路径约束**，不是障碍问题。做法是给 Nav2 一串沿车道中心线的航点。

### 15.1 路线是怎么生成的

脚本 `scripts/make_lane_route.py`：

1. 把 CAD 图里的**粗黑块**（5 个岛、围挡）当物理边界，**细线/虚线/箭头/停车位线**全部
   视为"可压过的漆"，不算障碍；
2. 对物理边界做距离变换，A* 的代价里加入"贴近边界"惩罚，路径自然落在车道中间；
3. 用 15 个锚点串成一个闭环，A* 逐段连通，Chaikin 平滑，按 0.25 m 等距重采样；
4. 用 `cad2map()` 换算到地图坐标系（与 §12 同一个变换）。

实测：**65 个航点、一圈 16.0 m、离围挡最近 0.45 m**（p5 0.58 m，中位 0.92 m）。

![车道航点路线](routes/lane_route_preview.png)

路线走向（CAD 系）：顶部车道 y≈3.32 向东 → 右上角拐下 → 右侧车道 x≈6.35 向南 →
绕右下岛的左侧下到底 → 向东绕到岛右后方 → 爬回中间车道 y≈2.42 → 向西横穿 →
左侧车道 x≈0.25 向北 → 回到起点。

### 15.2 跑之前：地图必须是「导航版」

| 地图 | 车道漆 | 能不能跑航点 |
|---|---|---|
| `src/fishbot_nav2/maps/fishbot_map.pgm` | 当障碍（0.1 m 内是致命区） | ❌ 航点正好压在漆上，规划会失败 |
| `src/fishbot_nav2/maps/fishbot_map_nav.pgm` | 全部改成可通行 | ✅ 航点路线的目标图 |

热换图（map_server 已起）：

```bash
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
"{map_url: '/home/lzt/project/fishbot_v2_slam_ros2/src/fishbot_nav2/maps/fishbot_map_nav.yaml'}"
```

### 15.3 一条龙命令

```bash
source /opt/ros/humble/setup.bash
source /home/lzt/project/fishbot_v2_slam_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1

# 1) 驱动 + TF + nav2（前面 §14.4 的三条）
# 2) 设初始位姿（激光在地图里的位姿；之前实测 B=（4.250,1.106,78.6°））
python3 /home/lzt/project/.pose_init.py --x 4.250 --y 1.106 --yaw-deg 78.6 --cov 0.02 --repeats 5
# 3) 跑一圈
python3 "/home/lzt/project/fishbot_v2_slam_ros2/cad map/scripts/follow_route.py" --loop 1
```

参数：

- `--loop 3` 连跑 3 圈；`--start 12` 从第 12 个航点开始；
- `--mode each` 改用 `FollowWaypoints`（每个点停一下，慢但稳），默认 `through`
  （`NavigateThroughPoses`，一条路径连续跑，更顺）；
- `--dry-run` 只打印前几个点，不发目标。

### 15.4 注意

1. **航点用 map 帧**，所以坐标系和 §12 的挡板一致；换地图（重扫）后要重跑
   `make_lane_route.py` 更新 JSON。
2. 定位仍会漂（§14.5），跑长圈建议每圈或每两圈补发一次初始位姿。
3. 航点间距 0.25 m，Nav2 的 `NavigateThroughPoses` 会在点之间自己规划；如果发现
   它在两个点之间抄近路切到岛里，把 `--step` 调小（如 0.15）重新生成。
4. 想换路线走向，改 `make_lane_route.py` 顶部的 `ANCHORS` 再重跑即可（锚点是 CAD 坐标）。

## 16. 完整任务：出位 → 跑圈（红灯/会车/超车）→ 进位 → 充电（循环）

一个**周期**：

1. **出位**：从车位上直线倒出来 → 原地转成向东；
2. **跑圈**：从 **三条路径里随机抽一条**（v1/v2/v3，310~362 个航点，8 条车道全走一遍，
   途中红灯停、路口会车停、有借道超车段）；
3. **进位**：开到目标车位正南的对准点 → 原地转正朝北 → 直线开进车位；
4. **充电**：如果进的是 **3 号车位**（有充电座），等 `/battery` 充到目标电量再继续。

停车顺序默认 `cycle = [2, 1, 3]`（先 2 号、再 1 号、再 3 号充电），按此循环。

### 16.1 设计要点

| 项目 | 做法 |
|---|---|
| 双向车道 | 车道中心线偏移 ±0.20 m（车道净宽 0.80 m，双向各 0.40 m）：东西向**东行→线南侧**、西行→线北侧；南北向**北行→线东侧**、南行→线西侧 |
| 路线 | 场地抽象成"三横四竖"交叉口图，路径 = 交叉口序列（见 §16.1.1）。三条路径 **v1/v2/v3**，每圈随机抽一条 |
| 红绿灯 | `L1` 在 CAD (4.20,3.30)（顶车道）、`L2` 在 (2.16,2.20)（中车道）；航点标 `kind:"light"`，执行端**停车等绿灯** |
| 会车 | `Y1` (2.16,2.20)、`Y2` (4.20,2.20)，航点带 `dwell:2.0`，执行端到点停 2 s |
| 超车 | `top_e` 的 s=1.10~2.10 段横向偏移 0.35 m、`left_n1` 的 0.90~1.70 段偏移 0.30 m（借对向道），该段限速 0.15 |
| 车位 | 上方右侧三个车位（CAD）：1 号 x=4.23、2 号 4.57、3 号 4.93，中心 y=3.97；内腔 0.30 m 宽 × 0.36 m 深 |
| 进出车位 | 不写进航点：nav2 只负责"开到车位正南的车道对准点（y=3.24）"，然后**原地转正朝北 → 用里程计直线走 0.70 m**（AMCL 有 ±5~10 cm 抖动，最后这一段用 odom 反而更稳） |
| 速度 | 直道 0.18 / 转弯 0.10 / 路口 0.08 / 车位 0.045 m/s，逐点写在 `v` 里，执行端按段取最小值限速 |

#### 16.1.1 五条路径（每圈随机抽一条，最后一圈固定回充电位）

场地抽象成 12 个交叉口：

```
   TL --- TC --- TD --- TR      TOP  y=3.30
    |      |      |      |
   ML --- MC --- MD --- MR      MID  y=2.20
    |      |      |      |
   BL --- BC     BD --- BR      BOT  y=0.40（BC–BD 之间是足球场凹口，不通）
   竖道 x：LEFT 0.40 / C 2.16 / D 4.20 / RIGHT 6.30
```

路径 = 交叉口名字序列，`lane_pts()` 自动按右侧通行偏移。五条路径**都覆盖 8 条车道全长、
都经过 L1/L2 两个红绿灯、都经过 Y1/Y2 两个会车点**（超车只在部分路段，符合"除超车外
其他场景每种路径都要有"的要求）：

| 路径 | 形状 | 出口朝向 | 航点 / 长度 | 实测最小离墙 | 超车航点 |
|---|---|---|---|---|---|
| `v1` | 外圈 + 内圈"8 字" | 向东 | 361 / 41.38 m | 17.0 cm | 10 |
| `v2` | v1 的反向（镜像绕行） | 向西 | 363 / 41.14 m | 13.0 cm | 6 |
| `v3` | 先左内圈、再右侧大圈（**右侧 S 弯 + 红绿灯原地掉头**） | 向西 | 337 / 38.55 m | 13.0 cm | 0 |
| `v4` | 右侧大 8 字 + 左上小环 | 向东 | 280 / 31.67 m | 13.0 cm | 11 |
| `v5` | 左侧小 8 字 + 右侧大圈（顶部来回） | 向西 | 282 / 32.26 m | 17.0 cm | 11 |

五条路径的车道覆盖最大缺口 0.28~0.35 m（阈值 0.45），离物理边界均 ≥13 cm。
所有路口按"两条右侧偏移线的交点"接驳（不斜切弯角），相邻航点间无 >0.25 m 的斜段。

`v3` 比另外四条多两个动作（只加在 v3，其余四条不变）：

| 动作 | 位置 | 做法 | 航点标记 |
|---|---|---|---|
| **右侧 S 弯** | 右下竖道 `BR->MR`（y 0.60~2.40，1.8 m 长） | 在 0.20~1.60 m 段叠一个正弦横向偏移，振幅 ±0.15 m、一个完整周期 | `kind="scurve"`（11 个点） |
| **原地掉头** | 顶车道 `L1`（x=4.20, y=3.30）停止线后 | 等绿灯 → 原地转 180° → 按新朝向前进 1.0 m（原路返回一段）→ 再转回原朝向 → 继续原路线 | `kind="uturn"`（1 处，`uturn_run=1.0`） |

掉头是"掉过去、走一段、再掉回来"，所以车上看到的是一条"回头路"：转弯半径 0.285 m，
前后共两次 180° 原地旋转（用 `/odom` 闭环，误差 ≤3°）。`v1/v2/v4/v5` 不含这两个动作。
红绿灯改为**双向停止线**：东行停在灯前 0.62 m、西行停在灯另一侧 0.62 m，
所以五条路径（有东有西）都能遇到并且停在正确的停止线。

#### 16.1.2 怎么做到"随机但最后一定回充电位"

| 机制 | 做法 | 效果 |
|---|---|---|
| 路径 | 5 条路径洗成一叠牌，每圈抽一张，抽完再洗；洗牌时保证首张不等于上一圈那张 | 5 圈内不重复、跨轮也不会连着同一条，看起来没有固定顺序 |
| 车位 | 非最后一圈在 **1/2 号位**里随机（不跟当前位重复），3 号位（充电位）留给收尾 | 每圈进的车位不一样 |
| 收尾 | `--cycles N` 的第 N 圈强制 `nxt = charge_slot(3)`，停了才 `wait_charge()` | 无论随机抽到哪条路径，最后一圈一定回充电位并等充满 |
| 复现 | `--seed` 固定随机序列 | 演示/调试时可重放 |

`--cycle` 用默认值 5 时，就是"跑 5 圈，每圈一条不同路径，最后一圈回充电位"；`--cycles 0`
（0 = 无限）时不会自动收尾，需要 `Ctrl+C`。

改路径只需改 `make_mission.py` 顶部的 `TOURS`（交叉口序列 + 超车段 + `scurves` 正弦弯 +
`uturn` 原地掉头），重跑即可。

### 16.2 生成与预览

```bash
cd "/home/lzt/project/fishbot_v2_slam_ros2/cad map/scripts"
python3 make_mission.py            # → ../routes/mission.json + mission_preview.png
```

产物：
- `mission_preview.png`：五条路径叠在一起（**红=v1、蓝=v2、绿=v3、紫=v4、橙=v5**）
- `mission_v1.png` ~ `mission_v5.png`：单条路径
- `mission_five.png`：五条并排对照图（带中文标题）

图例：彩色线=行驶路径，黄圈=红绿灯停止线，绿圈=会车点，紫点=超车借道段，
青色=三个停车位。

航点 JSON 里每个点带：`x,y,yaw`（CAD 系）、`map_x,map_y,map_yaw`（map 系，执行用）、
`v`（限速）、`kind`（`path`/`light`）、`leg`、`s`。文件末尾的 `parking` 段给出
三个车位的 `cad` / `map` / `mouth_map` / `lane_map` 以及 `cycle`、`charge_slot`。

改路线只需改 `make_mission.py` 顶部的 `TOURS`（每条路径的交叉口序列 + 超车段）/
`LIGHTS` / `YIELDS` / `SLOTS` / `SLOT_CYCLE`，重跑即可。

### 16.3 执行

```bash
source /opt/ros/humble/setup.bash
source /home/lzt/project/fishbot_v2_slam_ros2/install/setup.bash
export ROS_LOCALHOST_ONLY=1

# 0) 驱动 + TF + nav2（§14.4），并加载导航版地图（§15.2）
# 1) 把车停进 2 号车位，设初始位姿
python3 /home/lzt/project/.pose_init.py --x <laser_x> --y <laser_y> --yaw-deg <laser_yaw> --cov 0.02 --repeats 5
# 2) 先空跑看计划（默认 5 圈、每圈随机一条路径、最后一圈回充电位）
python3 "./scripts/mission_runner.py" --dry-run --cycles 5 --start-slot 2
# 3) 实跑：跑 5 圈，最后一圈回 3 号充电位等充满
python3 "./scripts/mission_runner.py" --start-slot 2
# 4) 无限跑（不自动收尾）/ 指定只跑某条路径 / 复现随机序列
python3 "./scripts/mission_runner.py" --start-slot 2 --cycles 0
python3 "./scripts/mission_runner.py" --variant v2 --cycles 1
python3 "./scripts/mission_runner.py" --variant random --seed 7
# 5) 车位固定按 2→1→3 轮转（不用随机）
python3 "./scripts/mission_runner.py" --slot-order cycle --cycles 3
```

常用参数：

| 参数 | 默认 | 含义 |
|---|---|---|
| `--start-slot {1,2,3}` | 2 | 车现在停在第几个车位 |
| `--cycles N` | 5 | 跑几个周期（0 = 无限）；**最后一圈固定回充电位** |
| `--variant random/v1..v5` | random | 随机抽（牌堆）/ 固定某一条 |
| `--slot-order random/cycle` | random | 车位：随机 / 按 2→1→3 轮转 |
| `--light-wait S` | 10 | 收不到红绿灯数据多久后按通行处理 |
| `--charge-to P` | 0.98 | 充电充到多少电量（0~1）继续 |
| `--charge-timeout S` | 7200 | 充电最长等待 |
| `--dock-speed V` | 0.045 | 进出车位速度 |
| `--dry-run` | — | 只打印计划，不动作 |

`mission_runner.py` 做的事：

- 按 `light` / `dwell` 把该路径的航点切成 **5 段**，每段发一次 `NavigateThroughPoses`
  （段内取最小 `v`，用 `set_parameters` 写 `FollowPath.max_vel_x` / `max_speed_xy` 限速）；
- 到 `light` 点停车等 `/traffic_light_state`（1 红 2 黄 3 绿），黄/绿放行；
- 到 `dwell` 点停车 `dwell` 秒（会车）；
- 出位/进位用 `/cmd_vel` 直接控制：`rotate_to` 原地转到 102.4°（车头朝北），
  `drive_odom` 按 `/odom` 直线走 0.70 m，航向用 odom yaw 的 P 控制保持。

### 16.4 红绿灯识别

摄像头已经能出图：`fishbot_camera_driver` 从 ESP32 的 UDP 8887 收 JPEG（分片协议
`FBCH`），拼帧后发 `sensor_msgs/Image` 到话题 **`image`**。仓库原来没有识别节点，
新增了 `scripts/traffic_light_detector.py`：

```bash
python3 traffic_light_detector.py --debug          # 开窗口，先对齐 ROI
python3 traffic_light_detector.py                  # 正常跑
```

- 订阅 `image`，在归一化 ROI（默认 x 0.20~0.95、y 0.05~0.75）里用 **HSV** 找红/黄/绿色块
  （灯是彩色灯罩，颜色模式即可，不用 `--blink`）；`--min-area-frac` 控灵敏度，
  连续 `--debounce`（默认 5）帧一致才发布；
- 发布 `std_msgs/Int32` 到 `/traffic_light_state`（1=红 2=黄 3=绿），诊断字符串发 `/traffic_light_debug`。

**标定建议**：先把车停在停止线前，`--debug` 看 ROI 是否框住灯头；再调 `--min-area-frac`。
没做识别前可手动模拟：

```bash
ros2 topic pub /traffic_light_state std_msgs/Int32 "{data: 3}" -r 2   # 一路绿灯
ros2 topic pub /traffic_light_state std_msgs/Int32 "{data: 1}" -r 2   # 一路红灯（车会停住等）
```

### 16.5 车位与充电（实测数据）

三个车位在 CAD 图上是**地面漆**（不是实体墙），导航图 `fishbot_map_nav.pgm` 里已经全部
是可行区（§14.2），所以规划层面进出不封；实现上靠"对准点 + 原地转正 + odom 直行"，
不依赖地图开口。

**实测（不用改图）**：三个车位的入口本来就是敞开的（底部没有封线），从车道对准点到
车位中心的 40 个采样点在地图上全部是 free，离最近障碍 ≥0.24 m；所以"给车位留个边"
这件事图上已经满足，不需要动 PGM。真要让地图"看起来"有开口，改的也是标线（漆），
对实际通行没有影响。

| 车位 | CAD 中心 | map 中心 | 车道对准点 (map) |
|---|---|---|---|
| 1 | (4.23, 3.97) | (3.864, 1.212) | (4.021, 0.499) |
| 2 | (4.57, 3.97) | (4.196, 1.285) | (4.353, 0.572) |
| 3（充电） | (4.93, 3.97) | (4.548, 1.362) | (4.705, 0.649) |

充电判定：`/battery`（`sensor_msgs/BatteryState`）的 `percentage ≥ --charge-to`；
日志每 10 s 打一行电量/电压/电流。实车电池 11.66 V / 65% 时读数是准的（§14 实测）。

### 16.6 注意

1. **车位只有 0.30 m 宽**（车体 ≤0.2 m 宽时每边余量 5 cm），进位成功率取决于
   `--dock-speed` 和地面摩擦；第一次跑建议 `--dock-speed 0.03` 并在旁边盯着，
   停歪了就手动摆正再跑下一圈。
2. **会车/超车是写死的时序**，不是动态避让：它假设对向车在约定时刻出现在约定位置。
3. 跑圈期间 AMCL 会漂（实测连跑 5 个目标后 37 cm，§14.5）。进位前若发现位姿偏了
   （`ros2 topic echo /amcl_pose` 协方差 >0.05），先补一次初始位姿再起重位。
4. 段与段之间会短暂停顿（一条路径分 5 段 = 5 次目标切换），属正常。
5. 顶车道东行超车段宽 0.72 m，车宽 0.35~0.45 m 时够用；车更宽就把
   `OVERTAKES` 里的 `lateral` 调小或删掉这段。
6. **每圈随机换一条路径**：启动时日志会打印 `洗牌：本轮出牌顺序 ['v3','v1',...]`，
   每圈打印 `跑圈[v2 …]`；要复现某一轮用 `--seed`。五条路径出口朝向不同
   （v1/v4 向东，v2/v3/v5 向西），执行端 `undock()` 会直接转成对应朝向再开跑，
   不会多转一次 180°。
7. **最后一圈一定回充电位**：`--cycles 5` 的第 5 圈无论抽到哪条路径，跑完都进 3 号位
   并 `wait_charge()` 等电量 ≥ `--charge-to`；前面的圈在 1/2 号位之间随机，不会提前占
   充电位。想让它"永远跑下去"用 `--cycles 0`，此时不会自动收尾。
## 17. 闭环自动测试（地图 + 定位 + 规划是否可靠）

`scripts/round_trip_test.py` 把整圈路线连跑 N 遍，量化误差，输出报告：

```bash
python3 round_trip_test.py --traversals 3 --ref-yaw 285
# 或指定位姿解：--hypothesis A / B；不询问直接跑：--yes
```

流程：采一帧激光 → 在候选位姿附近局部拟合（±0.45 m、±20°）→ 发 `/initialpose`
→ 整圈 `NavigateThroughPoses` → 5 Hz 采样 AMCL，算**横向误差**（实际轨迹到参考路线
的最短距离）→ 每遍比较终点偏差，超过 `--reinit-drift`（默认 0.35 m）就重发初始位姿。

产物：`routes/roundtrip_report.md`（每遍用时/横向误差 mean·p90·max 表格）+
`routes/roundtrip_traj.png`（品红=参考路线，彩点=各遍 AMCL 轨迹）。

判读标准（本工程实测经验）：

| 指标 | 好 | 可接受 | 要处理 |
|---|---|---|---|
| 横向误差 p90 | < 10 cm | 10~20 cm | > 20 cm（会压线/切岛） |
| 单圈用时 | ≈ 41.5 m / 平均速度 | ±20% | 明显慢 = 频繁重规划 |
| 相邻两圈终点偏差 | < 10 cm | 10~35 cm | > 35 cm 必须补初始位姿 |

> 场地矩形 180° 对称，单帧激光分不出车位在东南还是西北；`--ref-yaw` 就是用一个
> 已知的朝向把两解分开（例如车头朝西南时给 285°）。

## 18. 地图更新：2026-12-22 新扫图（坡道 + 取货长方体）

2026-12-22 现场用新的 SLAM 扫图 `slam_raw/fishbot_map_slam_raw_20261222.yaml`（314×271 @0.03 m，origin (-3.907,-7.448)）
重新融合了一版导航图，已写入 `src/fishbot_nav2/maps/fishbot_map.yaml`（419×305 @0.02，origin (-0.640,-3.820)）：

- **输出仍对齐旧 map 坐标系**（挡板中心 (3.553,-0.771)、朝向 +12.40° 不变），`lanes.yaml` 不用改。
- **地标校准（2026-12-22，按融合图实测）**：顶部三车位框中心 map (3.876,1.205)/(4.208,1.278)/(4.550,1.353)；`slot_N_lane` 保留 `mission.json` 的 CAD 车道点；两个小环岛取**顶侧车道停车点** (1.080,0.150)（取货点A）/(4.850,0.940)（送货点B）（岛中心分别是 (1.246,-0.612)/(4.996,0.212)）；长方体 (5.260,-1.136)；坡道 (5.59,-1.88)。已同步写入 `src/fishbot_tasks/config/missions.yaml`；回充位姿改为 3 号充电位 `(4.550,1.353,102.4°)`（`mission.json` 的 `charge_slot=3`），同步改了 `charge_relocalizer.yaml` 与 launch 默认值。
- **长方体**：新扫图挡板内唯一的一团障碍（145 px），对齐后在 map 系 bbox x 4.88..5.71 / y -1.44..-0.88（中心 (5.26,-1.14)，约 0.8×0.45 m），用 `--stamp-slam` 盖进融合图（它落在 CAD 该处的岛形障碍内，图形上看不出差别，但以后即使 CAD 图不带它也会在）。
- **坡道**：现场确认在**底部车道正中间**（"中间车道下方那个车道"的右段，CAD y≈0.6、x 4.0..6.5 → map 约 (4.36,-2.13)→(6.81,-1.59)，中心 (5.58,-1.86)，CAD (5.25,0.6)），**上坡紧接着下坡**；该底部车道左段（轮滑场地下方）现场确认也可通行。2D 激光打不到坡面，新扫图里没有它的回波，**导航图里坡道不画障碍**（按可通行处理），限速/卡住检测由 `fishbot_tasks` 的 `slope_guard`（/imu 俯仰）负责。
- 旧图备份在 `maps/fishbot_map_20261204.pgm|yaml`；原始新扫图副本在 `slam_raw/fishbot_map_slam_raw_20261222.pgm|yaml`；预览 `preview/fishbot_map_20261222_preview.png`、校验叠图 `preview/fishbot_map_20261222_overlay.png`。

重跑命令（在 `cad map/` 下）：

```bash
python3 scripts/merge_barrier_map.py --slam slam_raw/fishbot_map_slam_raw_20261222.yaml \
  --cad maps/lane_map.yaml --out ../src/fishbot_nav2/maps/fishbot_map.pgm \
  --res 0.02 --force-center 3.553,-0.771 --force-rot 12.40 --wall 0.10 \
  --stamp-slam --preview preview/fishbot_map_20261222_preview.png \
  --overlay preview/fishbot_map_20261222_overlay.png
```

本次对 `scripts/merge_barrier_map.py` 的改动：`find_rotation` 搜索范围放宽到 ±45°、挡板拟合结果长宽比 >1 时自动 +90°、
新增 `--force-center/--force-rot`（把输出锁到指定坐标系的挡板位姿，避免每次重拟合让整张图漂移）、
新增 `--stamp-slam/--stamp-min-area`（把新扫图挡板内 ≥25 px 的连通障碍按对齐变换盖进输出图，去掉了贴墙 1~2 px 杂点）。

自检结果：输出挡板 7.307×4.296 m、墙厚 0.10 m；场地内与 CAD 逐格一致率 99.77%；图外洪泛进不了场地；
常用目标点全部 free；长方体盖章 1 团 145 px。**注意**：CAD 场地 7.0×4.2 比挡板内空 7.207×4.196 上下各多 2 mm，
会被墙压掉——这是实测场地与 CAD 的 2 mm 差，忽略。
