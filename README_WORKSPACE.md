# FishBot V2 SLAM and Navigation

`fishbot_v2_slam_ros2` 是 FishBot V2 的 ROS2 建图与导航工作空间，包含建图、TF 补齐和 Nav2 启动配置。

## 工程定位

- 提供 FishBot V2 的 SLAM 启动入口
- 提供 Nav2 导航启动入口
- 维护 `odom -> base_footprint -> base_link -> laser_link` 的 TF 关系
- 保存导航参数和示例地图文件

这个仓库默认依赖驱动层已经提供：

- `/scan`
- `/odom`
- `cmd_vel`

通常它与 `fishbot_v2_driver_ros2` 配合使用。

仓库内的 `fishbot_driver` 还提供 FishBot V2 上位机驱动，包括底盘、相机和音频 UDP 传输。

## 工作空间结构

```text
src/
├── fishbot_bringup/
│   └── fishbot_bringup/tf_pub.py          # 发布静态 laser 外参
├── fishbot_slam/
│   ├── launch/slam_launch.py              # 启动 slam_toolbox + tf_pub
│   └── config/mapper_params_online_async.yaml
├── fishbot_nav2/
│   ├── launch/fishbot_navigation.launch.py
│   ├── launch/lane_map_navigation.launch.py  # 车道地图导航（带初始位姿）
│   ├── params/fishbot_nav2.yaml
│   └── maps/fishbot_map.yaml                # 默认地图（融合图：SLAM 挡板 + CAD 车道）
├── fishbot_msgs/
│   └── msg/PeerPose.msg                   # 多车共享位姿
└── fishbot_multi/
    ├── launch/multi_robot.launch.py       # 两车（多车）位置互发 + 代价地图避让
    ├── fishbot_multi/peer_obstacle_cloud.py  # 对车位姿 → local_costmap 障碍点云
    ├── fishbot_multi/overtake_coordinator.py  # 超车协商状态机（/peers/overtake + /speed_limit）
    ├── config/multi_robot.yaml
    ├── README.md                          # 组网、启动、验证步骤
└── fishbot_tasks/
    ├── launch/tasks.launch.py             # 接驳 / 取送货 / 施工区借道 / 坡道
    ├── fishbot_tasks/planner.py           # missions.yaml → 可执行步骤
    ├── fishbot_tasks/mission_runner.py    # 跑步骤：nav2 + 精确停车/掉头/直行
    ├── config/missions.yaml               # 地标、锥体障碍区、任务（现场主要改这里）
    └── README.md                          # 四类任务、坡道限速、现场标定
```

## 包说明

### `fishbot_bringup`

- Python 包
- 只发布 `base_link -> laser_link` 静态 TF
- `odom -> base_footprint` 和 `base_footprint -> base_link` 由 `fishbot_driver` 发布

实现见 `src/fishbot_bringup/fishbot_bringup/tf_pub.py`。

另有 `charge_relocalizer`：车回充时（充电 + 静止）用固定的回充位姿覆盖 AMCL，
把这一趟里程累积的定位漂移清零。说明见 [回充重定位说明](docs/回充重定位说明.md)。

### `fishbot_slam`

- Python 包
- 启动 `slam_toolbox` 的 `async_slam_toolbox_node`
- 加载 `mapper_params_online_async.yaml`
- 同时启动只负责激光静态外参的 `tf_pub`

启动文件在 `src/fishbot_slam/launch/slam_launch.py:8`。

### `fishbot_nav2`

- CMake 包
- 引用官方 `nav2_bringup`
- 加载本仓库里的地图和参数文件
- 同时启动只负责激光静态外参的 `tf_pub`

启动文件在 `src/fishbot_nav2/launch/fishbot_navigation.launch.py:11`。

### `fishbot_multi`（多车同场）

- Python 包，负责两车（或多车）在同一场地里**互相知道位置**
- `pose_broadcaster`：把本车 `/amcl_pose` 发到 `/peers/poses`
- `peer_monitor`：聚合全场车辆 → `/peers/poses_viz`（RViz 直接看）、`/peers/<id>/pose`
- `fake_peer`：没有第二台车时的假车，用于本机验证
- `peer_obstacle_cloud`：把对车位姿画成实心圆盘点云 `/peers/obstacle_cloud`，
  喂给 `local_costmap` 的 `voxel_layer`（见 `fishbot_nav2/params/fishbot_nav2.yaml`
  里的 `peer_points` 项），两车规划时才会主动绕开对方
- `overtake_coordinator`：超车协商。后车在 `/peers/overtake` 上请求，前车减速
  （发 `/speed_limit` 给 nav2）并保持车道，让行 6 s 后用 3 s 缓慢加速回全速；
  谁超过谁只看两车位姿的几何关系，不写死角色
- 两车都用同一张 `fishbot_map_nav.yaml` 做 AMCL，`map` 系天然统一，不需要标定

组网（STA 接同一路由器）、DDS 自检、启动与验证步骤见
`src/fishbot_multi/README.md`。

#### 车道中心线标定（`config/lanes.yaml`）

`lanes.yaml` 就是「车道标定」：一圈闭环中心线（`frame_id: map`）+ 单侧车道宽
`lane_width`，`lane_points()` 再按左/右法向偏移出双向车道。

现在已经有一份**从 CAD 车道图生成**的初版：

- 文件：`src/fishbot_multi/config/lanes.yaml`（65 个点，逆时针）
- 来源：`cad map/routes/lane_route.json`（`make_lane_route.py` 用 CAD 车道图 +
  挡板实测位姿 `cx,cy=(3.553,-0.771)`、`rot=12.40°` 算到 map 系）
- 尺寸：`lane_width: 0.40`（单侧净宽 0.80 m，见 `cad map/README.md` §757）
- 校验：`outer` 一圈 17.20 m、`inner` 一圈 14.74 m（外侧比内侧长，方向正确）
- **状态：未经实车验证**——CAD 是理想图，真场地有摆放误差

标定分两步：

1. **不用动车（已做）**：从 CAD/地图量中心线 → 生成 `lanes.yaml`。
2. **要动车（待做）**：低速沿 `outer` 跑一圈，看是否居中、是否压线。偏了就改
   `points` 里对应的坐标（直道两端各一个点即可，弯道多给几个）。也可以现场用
   `/scan` 和地图比对后反推修正量。

跑之前先确认：

```bash
# 检查车道文件能否加载、两侧各多长
python3 - <<'PY'
from fishbot_multi.lane_route import load_route, lane_path_points
r = load_route('src/fishbot_multi/config/lanes.yaml')
for lane in ('outer', 'inner'):
    print(lane, len(lane_path_points(r, lane=lane, direction='ccw')), '点')
PY
```

> 有一点要记住：`points` 必须**逆时针**。CAD 导出的原始点序是顺时针（有向面积
> −8.607 m²），直接喂进去会让 `outer`/`inner` 左右反过来（实测 outer 反而更短）。
> 生成文件时已反转，`lane_route.py` 不做方向归一化。

### `fishbot_tasks`（场馆场景任务）

- Python 包，把「接驳 / 取送货 / 施工区借道 / 上下坡」做成 YAML 驱动的任务
- `planner`：读 `config/missions.yaml`，把环线切成段落、按 `stop_at` 插停车点、
  用 `zones` 让施工区绕行、把 `park_in_slot` 展开成「对准点 → 原地转 → 直行进位」、
  把 `park_side` 展开成「对准点 → 转成车头朝外 → `/odom` 倒车入位 → 停 → 开出」
- 默认 `shuttle` 是最左横车位倒车入位停 10 s；演示主任务 `lap_slot_3`：
  从 3 号充电位起步倒出 → 外环逆时针 → 横车位接驳 10 s → 左小环岛 2 s → 坡道 →
  长方体 5 s → 右小环岛 2 s → 回 3 号位（20 步）
- `mission_runner`：发 `/mission/path` 看路径，走 nav2 `NavigateThroughPoses`；
  停车、掉头、直行这类精确动作自己用 `/odom` 闭环，不依赖控制器
- `slope_guard`：`/imu` 俯仰 → 限速；Humble 下用速度闸门
  （`slope_gate_input`/`slope_gate_output`）把限速真正加上去；坡上给动力不走报 `STALL`
- `construction_preview`：只算不发车，RViz 看锥体区/原路/借道三条线
- `landmark_capture`：RViz `Publish Point` 点一下采地标，写 `landmarks_captured.yaml`
  覆盖默认值，不动机场里带注释的 `missions.yaml`
- 没上真车前先 `dry_run:=true` 看计划；接驳深度、锥体区、坡道阈值都要现场调

完整说明（坐标系换算、四个任务的步骤、现场三个旋钮、已知限制）见
`src/fishbot_tasks/README.md`。

## 依赖

- ROS2
- `slam_toolbox`
- `nav2_bringup`
- `tf2_ros`
- `geometry_msgs`
- `nav_msgs`

如果你的系统还没装，通常需要先安装对应 ROS2 发行版下的 `slam-toolbox` 和 `navigation2`。

## 构建

在工作空间根目录执行：

```bash
./build.sh
source install/setup.bash
```

`build.sh` 会自动加载 ROS 2 Humble 和 conda `ros` 环境（未加载时），并执行 `colcon build --symlink-install`；额外参数会透传给 colcon，例如 `./build.sh --packages-select fishbot_msgs`。

也可以手动构建，但务必先加载 ROS，否则 CMake 会报找不到 `ament_cmake`：

```bash
source /opt/ros/humble/setup.bash   # 或先执行 loadros
colcon build --symlink-install
source install/setup.bash
```

如果使用 conda `ros` 环境构建，该环境的 Python 里需要具备 ROS 构建期依赖（本机已安装）：`empy==3.3.4`、`lark`、`catkin_pkg`、`pyyaml`、`lxml`、`pyparsing`。

仓库已经忽略 `build/`、`install/`、`log/`，这些目录是本地构建产物，不会再被提交。

### 每个新终端都要加载环境

`ros2` 只会在 `AMENT_PREFIX_PATH` 里找包。**每开一个新终端**都要先加载本工作空间，
否则会报：

```text
Package 'fishbot_nav2' not found: "package 'fishbot_nav2' not found, searching: ['/opt/ros/humble']"
```

最省事的写法（已包含 ROS 2 Humble）：

```bash
source ~/project/fishbot_v2_slam_ros2/setup_env.sh
```

它等价于手动执行 `source /opt/ros/humble/setup.bash && source install/setup.bash`，
并会把 `fishbot_nav2` 实际解析到的路径打印出来，方便确认。
注意要 `source`（前面加点），不要 `./` 执行，否则环境变量不会留在当前 shell。

想永久生效，可把它加到 `~/.bashrc` 末尾（先确认路径）。

## 音频播放与延迟

`fishbot_driver` 通过 `/audio/spk` 接收 `fishbot_msgs/msg/AudioFrame`，将 16 kHz 单声道 PCM16 音频重采样为设备使用的 8 kHz 格式，再通过 UDP 端口 `8885` 发送给下位机。

当前上位机音频配置：

- SPK 自动增益默认关闭，避免将底噪放大；所有音频启动文件的 `speaker_auto_gain` 默认值均为 `false`
- 上位机向下位机发送 1024 字节音频包；8 kHz、16 bit、单声道下每包对应 64 ms 音频
- TTS、AI TTS 和文件播放会快速投递开头 3 个音频包，之后恢复 64 ms 实时发送节奏
- 快速投递用于尽快满足下位机已有的 3 包启动预缓存，避免上位机再额外等待两个 64 ms 发送周期

完整驱动可以这样启动：

```bash
ros2 launch fishbot_driver fishbot_driver.launch.py
```

也可以单独测试 TTS 扬声器：

```bash
ros2 launch fishbot_driver tts_speaker.launch.py
ros2 topic pub --once /speech/tts/input std_msgs/msg/String "{data: '你好，现在开始语音测试。'}"
```

下位机当前会收到 3 个 1024 字节包后才开始向 USB UAC 扬声器写数据，因此实时采集的音频无法仅靠上位机完全消除这段启动延迟：上位机在未来音频尚未产生时，无法提前发送后续两包。若要真正改为收到第一包立即播放，需要同步降低下位机的启动/恢复预缓存；代价是网络抖动时更容易出现断音或爆音。

## 建图

建图时只启动一套底盘驱动、一套 `slam_toolbox` 和一个 RViz。不要同时启动
`slam_launch.py` 与独立的 `async_slam_toolbox_node`，也不要额外启动
`tf_pub` 或 `static_transform_publisher`。

终端 A，启动底盘、雷达和里程计：

```bash
cd ~/fishbot_v2_slam_ros2
source /opt/ros/humble/setup.bash
source ~/fishbot_v2_slam_ros2/install/setup.bash

ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.4.1 \
  port:=8888 \
  odom_debug:=1
```

终端 B，启动建图：

```bash
cd ~/fishbot_v2_slam_ros2
source /opt/ros/humble/setup.bash
source ~/fishbot_v2_slam_ros2/install/setup.bash

ros2 launch fishbot_slam slam_launch.py
```

终端 C，启动 RViz：

```bash
source /opt/ros/humble/setup.bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 rviz2
```

RViz 设置为 `Fixed Frame: map`，只添加以下显示：

- `Map`：`/map`
- `LaserScan`：`/scan`
- `TF`

当前 SLAM 参数文件在 `src/fishbot_slam/config/mapper_params_online_async.yaml`，关键配置包括：

- `odom_frame: odom`
- `map_frame: map`
- `base_frame: base_link`
- `scan_topic: /scan`
- `mode: mapping`

建图启动后快速检查：

```bash
ros2 node list
ros2 topic info /map -v
```

`/map` 必须只有一个发布者，且发布者应为 `/slam_toolbox`。如果看到两个
`slam_toolbox` 或 `Publisher count: 2`，先停止重复进程再继续建图。

### 保存地图

在工作空间根目录（包含 `src/` 和 `install/` 的目录）打开新终端执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p src/fishbot_nav2/maps
ros2 run nav2_map_server map_saver_cli \
  -f "$PWD/src/fishbot_nav2/maps/fishbot_map"
```

`$PWD` 自动展开为当前项目目录的绝对路径，无需按每个人的代码位置修改。
路径用双引号包裹，也支持项目目录中包含空格。保存时需保持建图节点运行并正常发布 `/map`。
> ⚠️ **注意**：`maps/fishbot_map.*` 目前存放的是**融合图**（SLAM 实测挡板 + CAD 车道内容，导航默认用它），
> 原始 SLAM 扫描在 `map/slam_raw/fishbot_map_slam_raw.*`（是重跑融合的输入，不放在导航目录里）。
> 用上面的命令保存地图会**覆盖**融合图，导致下次导航悄悄换成另一套坐标系。
> 要保留建图结果请换一个文件名，例如 `-f "$PWD/src/fishbot_nav2/maps/slam_map"`，
> 再用 `map:=.../slam_map.yaml` 指定；确实要更新融合图时，改完 SLAM 扫描再跑
> `map/scripts/merge_barrier_map.py`（见 `map/README.md` §12）。

## 导航

已有地图后，可以启动 Nav2：

```bash
ros2 launch fishbot_nav2 fishbot_navigation.launch.py
```

默认会加载：

- 地图：`src/fishbot_nav2/maps/fishbot_map.yaml`（**融合图** = SLAM 实测挡板 + `map/` 包生成的
  CAD 车道内容：423×307 px、0.02 m/px、origin (-0.680, -3.840)，覆盖 8.46 m × 6.14 m；
  挡板中心线 7.366 m × 4.326 m、实测旋转 +12.40°。生成方法见 `map/README.md` §12）
- 参数：`src/fishbot_nav2/params/fishbot_nav2.yaml`

你也可以在启动时覆盖：

```bash
ros2 launch fishbot_nav2 fishbot_navigation.launch.py map:=/path/to/map.yaml params_file:=/path/to/nav2.yaml
```

地图文件名沿用 `fishbot_map.yaml`，所以下面这条老命令和上面的简写**加载的是同一张融合地图**：

```bash
ros2 launch fishbot_nav2 fishbot_navigation.launch.py \
  map:="$PWD/src/fishbot_nav2/maps/fishbot_map.yaml" \
  params_file:="$PWD/src/fishbot_nav2/params/fishbot_nav2.yaml" \
  use_sim_time:=False
```

### 用车道地图导航（推荐）

```bash
ros2 launch fishbot_nav2 lane_map_navigation.launch.py
```

可用参数：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `initial_x` / `initial_y` / `initial_yaw` | 空 / `0.0` / `0.0` | AMCL 初始位姿（米、弧度）。给出 `initial_x` 就会自动下发 `/initialpose`，不用在 RViz 里点 2D Pose Estimate |
| `rviz` | `true` | 是否一起启动 RViz |
| `use_sim_time` | `False` | 实车 `False`，仿真 `True` |
| `laser_yaw_deg` | `158.0` | 激光相对 `base_link` 的外参 yaw |

单独下发一次初始位姿：

```bash
ros2 run fishbot_bringup set_initial_pose --ros-args -p x:=0.5 -p y:=0.5 -p yaw:=0.0
```

> 车道地图上机器人上电位置默认取地图原点附近；如果现场摆放位置固定，
> 建议用 `initial_x/initial_y/initial_yaw` 固化，第一次请先确认取值正确。

### 把地图发到实车上

fishbot 的架构是 **PC 跑 Nav2 + 小车只跑底盘驱动**，所以地图不需要拷到车上，
只要 PC 和小车连上同一个热点、处于同一 DDS 域，PC 发布 `/map` 小车就会采用。
（小车固件不开 22/SSH 端口，拷文件这条路不通。）

一键下发（默认发 `src/fishbot_nav2/maps/fishbot_map.yaml` 即融合图：SLAM 挡板 + CAD 车道）：

```bash
./scripts/send_map_to_car.sh              # 发布 60s，期间车上导航即可生效
./scripts/send_map_to_car.sh --check      # 只检查地图、环境、小车连通性
./scripts/send_map_to_car.sh /path/x.yaml --hold 120
```

脚本会起一个只含 `map_server` + `lifecycle_manager` 的小栈，把地图以
transient_local QoS 发布到 `/map`，然后保持一段时间，供车上 StaticLayer / AMCL 订阅。
已验证：发布 → 收到地图 → `map_saver_cli` 回读，与原图逐字节一致
（换成当前的融合图 423×307 / 0.02 同样可用；`nav2_map_server` 直接加载该文件也已验证通过）。

前提与排错：

- 本机应有 `192.168.4.x` 网卡（连小车的 USB/WiFi 热点），`ping 192.168.4.1` 通
- PC 与小车 `ROS_DOMAIN_ID` 必须相同（默认都是 0），RMW 实现也要一致
- `ros2 node list` 在 PC 上看不到小车节点时，先在小车上把导航/驱动起起来
- 换用 `lane_map_navigation.launch.py` 或 `fishbot_navigation.launch.py` 直接在本机起
  Nav2 时，PC 本身就是地图源，不需要这个脚本

## TF 约定

这个仓库假设机器人使用如下坐标关系：

- `odom -> base_footprint`：`fishbot_driver` 根据里程计发布
- `base_footprint -> base_link`：`fishbot_driver` 发布的静态 TF
- `base_link -> laser_link`：`fishbot_bringup/tf_pub.py` 发布的静态外参
- `map -> odom`：由 `slam_toolbox` 或 `amcl` 维护

不应存在额外的动态 `odom -> base_link`。否则 `base_link` 会出现两条 TF 路径，
导致 SLAM 位姿抖动和消息过滤器丢帧。

静态外参在 `src/fishbot_bringup/fishbot_bringup/tf_pub.py` 中写死：

- 平移：`x=0.1, y=0.0, z=0.1`
- 偏航：`pi`

如果你的激光安装位姿变了，需要同步修改这里。

## 建图回归修复

历史提交 `fd1ed1e` 在底盘驱动中加入了额外的 168 度激光数组旋转，同时新增了
`base_footprint -> base_link`，但旧的动态 `odom -> base_link` 仍由 `tf_pub` 发布。
这会同时造成激光几何错位和 TF 路径冲突。

当前版本已恢复与已验证版本一致的激光数组处理，并让 `tf_pub` 只发布激光静态
外参；轮速话题、机器人配置同步和协议补零等最新底盘功能保持不变。

## 语音 / 自然语言指挥（可接豆包等大模型）

多车同场时，人可以直接说话指挥本车，也能用一句话发起超车协商。
`fishbot_multi` 里带了一个完整闭环：**说话 → 大模型出意图 JSON → 校验 → 执行 → 上报**。

### 组成

| 节点 | 作用 |
|---|---|
| `voice_agent` | 总控：收 `/voice_command`，调大模型，校验意图，串行执行，回 `/agent_reply`，状态发 `/agent_status` |
| `safety_guard` | 串在 `/cmd_vel` 上：前方有障碍就停、红灯停、黄灯等绿，拦下来的次数报给 agent |
| `traffic_light_detector` | 用 `/image_raw` 检测红/黄/绿 |
| `overtake_coordinator` | 多车超车状态机，收 `/overtake_command`（`request[:目标车id]` / `cancel`） |

### 话题

| 话题 | 类型 | 方向 |
|---|---|---|
| `/voice_command` | `std_msgs/String` | 输入：一句话 |
| `/agent_reply` | `std_msgs/String` | 输出：一句话回复（接 TTS 直接念） |
| `/agent_status` | `std_msgs/String` | 输出：`THINKING / INTENT / RUNNING / DONE / FAILED / CANCELLED` 进度 |
| `/scene_view` | `sensor_msgs/CompressedImage` | 输出：JPEG 画面，给多模态大模型/小程序看 |
| `/overtake_command` | `std_msgs/String` | 输入：`request` 或 `cancel` |

### 启动（先用 mock 验证通路，不花钱、不动车）

```bash
# 终端 1：导航（安全闸挂在 /cmd_vel 上）
ros2 launch fishbot_nav2 fishbot_navigation.launch.py

# 终端 2：感知 + 安全闸 + 语音
ros2 launch fishbot_multi safety.launch.py
ros2 launch fishbot_multi voice_agent.launch.py provider:=mock

# 终端 3：说话
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: '用外道逆时针跑两圈'}"
ros2 topic echo /agent_reply
```

### 接豆包（火山方舟 / 任意 OpenAI 兼容接口）

```bash
export OPENAI_API_KEY=你的key
export DOUBAO_BASE_URL=https://ark.cn-beijing.volces.com/api/v3
export DOUBAO_MODEL=doubao-pro-32k   # 换成你开通的模型/推理接入点 ID

ros2 launch fishbot_multi voice_agent.launch.py \
  provider:=doubao base_url:=$DOUBAO_BASE_URL model:=$DOUBAO_MODEL
```

`voice_agent` 会自动把动作表、场地规则、`knowledge/` 里的资料拼成系统提示词发给模型，
模型回一个 JSON 意图，校验不过会重试一次，再不行就回"没听懂"。
支持的动作用 `python3 -m fishbot_multi.voice.schema` 打印，加新动作只改 `schema.py` 的 `SPECS`
和 `executor.py` 的一个 `_do_xxx`。

### 安全边界（写死在代码里）

- 速度上限 0.35 m/s、距离上限 20 m，参数超界直接拒；
- 一句话里涉及"撞/挤/贴着"一律拒绝；
- 所有运动最终都走 `/cmd_vel → safety_guard`，障碍/红灯在那一层兜底；
- 没起 nav2 时 `drive_lane`/`u_turn`/`navigate` 会明确回"没做成：nav2 动作服务器没起来"，不会瞎走。

详细接入说明见 [docs/豆包接入说明.md](docs/豆包接入说明.md)。

## 推荐使用顺序

1. 启动 `fishbot_v2_driver_ros2`，确认 `/scan` 和 `/odom` 正常
2. 启动 `fishbot_slam` 完成建图并保存地图
3. 启动 `fishbot_nav2` 加载地图进行导航

## 📄 源码使用许可

本项目上位机源码仅授权用于个人学习、非商业性科研及教学。

未经杭州鱼香机器人科技有限公司书面授权，禁止：

1. 将本项目源码及其修改版本用于任何商业用途。
2. 将源码用于商业产品开发、生产、销售或商业服务。
3. 复制、修改、移植或二次封装源码，用于制作同类商业产品。
4. 未经授权公开分发本项目源码及其修改版本。

**底层控制器固件不开放源码，禁止未经授权的逆向工程、破解及篡改，法律另有强制性规定的除外。**

如需商业使用，请联系杭州鱼香机器人科技有限公司获取书面商业授权。

详细许可条款请参阅 [LICENSE](LICENSE) 文件。
