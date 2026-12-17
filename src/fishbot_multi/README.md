# fishbot_multi —— 多车同场位置互发

两台（或多台）FishBot V2 在同一个场地里共同展示时，彼此要能实时知道对方在哪，
才谈得上排队、跟车、超车。本包负责最底层那一步：**把每辆车的位姿放到一个共享话题上，
任意一辆车都能拿到场上所有车的位置**。

## 1. 为什么这样设计

| 问题 | 做法 | 原因 |
| --- | --- | --- |
| 两车坐标怎么统一 | 都用同一张固定原点静态地图做 AMCL，位姿都在 `map` 系 | `src/fishbot_nav2/maps/fishbot_map_nav.yaml` 的 origin 固定，两车地图完全一致，map 系就是同一套世界坐标，**不需要任何标定/对齐** |
| 用什么传 | 话题，不碰 TF | 两车的 TF 树都叫 `map/odom/base_link`，塞进同一个 TF 会撞名；话题各自独立、可配 QoS |
| 谁发、发多少 | 每辆车只发**自己那一条**到 `/peers/poses` | 订阅端按 `robot_id` 聚合，天然支持 N 辆车；不会互相覆盖，也不怕谁后启动 |
| 用什么 QoS | `best_effort` + `keep_last(1)` | 位置数据丢一帧无所谓，但不能为了可靠传输排队把实时性拖垮；两端必须一致，否则匹配不上 |

**前提：多车同场时两辆车都跑 nav2 + AMCL，禁止再各自跑 `slam_toolbox`。** 建图只做一次，
两车加载同一张图。

## 2. 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/peers/poses` | `fishbot_msgs/PeerPoseArray` | 每辆车各发一条 | 只含自己，`header.frame_id=map` |
| `/peers/poses_viz` | `geometry_msgs/PoseArray` | peer_monitor 发 | RViz 直接加 PoseArray 显示插件即可看到全场车的位置 |
| `/peers/<id>/pose` | `geometry_msgs/PoseWithCovarianceStamped` | peer_monitor 发 | 只想单独订阅某一辆车时用 |
| `/peers/obstacle_cloud` | `sensor_msgs/PointCloud2` | peer_obstacle_cloud 发 | 对车画成的实心圆盘点云，喂给 nav2 的 `local_costmap` 做避让 |
| `/peers/overtake` | `fishbot_msgs/PeerOvertake` | 每辆车只在自己状态变化时发 | 超车协商：后车请求 / 前车让行 / 开始超车 / 回到正常 |
| `/speed_limit` | `nav2_msgs/SpeedLimit` | overtake_coordinator 发 | 让行时按百分比压速度，nav2 的 `controller_server` 订阅（见第 8 节） |

节点：

- `pose_broadcaster`：订阅 `/amcl_pose`，按 `rate_hz` 广播自己；超过 `stale_timeout`
  没有新定位就**停发**（别人不会看到一辆“卡住的幽灵车”）。
- `peer_monitor`：聚合所有车、按 `robot_id` 去重、剔除过期条目，发 `_viz` 与每车单独话题，
  1 Hz 打印 `在线车辆 2 辆：robot1(1.00,0.00) robot2(2.00,1.50)`，`expected_ids` 里的车没出现会告警。
- `peer_obstacle_cloud`：把对车位姿画成实心圆盘点云发给 `local_costmap` 的障碍层，
  两车规划时才会主动绕开对方（见第 7 节）。
- `overtake_coordinator`：超车协商的状态机，一个节点同时扮“后车”和“前车”两个角色，
  在 `/peers/overtake` 上广播自己的状态，让行时往 `/speed_limit` 发限速（见第 8 节）。
- `fake_peer`：假车，没有第二台实车时用来验证整条链路。

## 3. 现场组网（两车挂到同一个 2.4 GHz 局域网，STA 模式）

默认每台车是 AP 模式（`FISHBOT_xxxx`，车 `192.168.4.1`、笔记本 `192.168.4.2`），
两车各自 AP 时互相看不见，必须让它们挂到同一个 2.4 GHz 局域网下：
**一台路由器**、**手机热点**、或**某台电脑开的热点**（见 3.2）都行。
FishBot V2 只支持 2.4 GHz，5 GHz 的 SSID 一定连不上。

### 3.1 把车从 AP 切到 STA

**方式一（官方，最稳）**：Type-C 数据线连车 → 打开
<https://fishros.com/#/config-assistant> → 「扫描配置」→ 改 Wi-Fi 名称/密码 → 写入；
然后**连续按两次 `ROOT`** 把模式切到 `wifi:sta`，看 OLED：`wifi:sta` 且显示分配到的 IP。

**方式二（已有 AP 连接时，可直接写参数）**：

```bash
# ① 先用 AP 模式连上某台车（SSID=FISHBOT_xxxx，密码 88888888），启动驱动
ros2 launch fishbot_driver base_laser.launch.py device_ip:=192.168.4.1

# ② 写入 STA 的 SSID/密码，并把模式设成 sta
ros2 param set /fishbot_base_driver wifi_sta_ssid "场地WiFi"
ros2 param set /fishbot_base_driver wifi_sta_pass "WiFi密码"
ros2 param set /fishbot_base_driver wifi_mode sta
# 也可以顺手改 AP 名称，避免两台车重名：
# ros2 param set /fishbot_base_driver wifi_ap_ssid FISHBOT_A
```

> ⚠️ **实测（2026-12-15）：参数只是写进了车的配置，运行中不会立刻切换。**
> 写完 `wifi_mode sta` 再读回仍是 `sta`，但车照旧广播 `FISHBOT_xxxx`、仍以 AP 在线。
> 必须**按一次 `RST` 或断电重启**，车才会按新配置去连 STA；重启后 OLED 显示新 IP。
> 如果重启后连不上，连按两次 `ROOT` 把模式切回 AP 再排查。

**③ 车换 IP 后**，driver 要连新 IP（OLED 上直接看，或路由器后台 DHCP 列表）：

```bash
ros2 launch fishbot_driver base_laser.launch.py device_ip:=<车的新IP>
```

两台车分别做一遍（AP 名不同更好区分）。**两台笔记本也接同一个局域网**。

> ⚠️ 切到 STA 后车不再提供热点，想改回 AP：连上局域网后
> `ros2 param set /fishbot_base_driver wifi_mode ap` 再重启（或双击 `ROOT` 切回）。

### 3.2 没有路由器：用电脑开热点

实测可行（本机 Ubuntu 22.04 + NetworkManager 1.36）。有**两块以上无线网卡**时有两种拓扑，
区别只在“车要不要切 STA”：

**拓扑 B（推荐，不用动车）：车保持 AP，电脑三块网卡分工**

```text
        ┌──────────── 电脑 ────────────┐
 wlp2s0 │ 连家里/现场 WiFi（上网）      │
 wlx…900e│ 连车的热点 FISHBOT_xxxx ──────┼──► 本车 192.168.4.1（AP 模式，不动）
 wlx…f80eef│ 自己开热点 10.42.0.1 ──────┼──► 对方 Orin 10.42.0.x
        └──────────────────────────────┘
```

关键点：**车本身不跑 DDS**，它只是被 driver 用 UDP 读数据的设备；真正交换 `/peers/poses`
的是两台电脑。所以只要对方 Orin 和这台电脑在同一个热点网段（`10.42.0.0/24`）就能互通，
**不需要打通 `192.168.4.0/24` 和 `10.42.0.0/24` 两个网段，也不需要在车上加路由**。

```bash
# 保持车 AP 连接（AP 模式，SSID=FISHBOT_xxxx）不动
nmcli device wifi connect FISHBOT_xxxx password 88888888 ifname wlx6c1ff7e0900e

# 另一块网卡开热点给对方的 Orin（2.4GHz，通道 11，和车 AP 的通道错开）
nmcli device wifi hotspot ifname wlx6c1ff7f80eef \
  ssid FISHBOT_FIELD band bg channel 11 password fishbot8888

# 自检：三块网卡同时在，上网 + 车都通
ping -c2 223.5.5.5
ping -c2 192.168.4.1
```

实测（2026-12-15）：热点（`10.42.0.1/24`）与车 AP 连接（`192.168.4.2`）、外网**三者同时在线**，
`/scan` 仍是 9.93 Hz，互不干扰。

**拓扑 A：车都切 STA，全部挂同一个热点**（见 3.1；车上不了网时也能用，但要重启车才生效）

```bash
nmcli device wifi hotspot \
  ifname wlx6c1ff7f80eef \
  ssid FISHBOT_FIELD \
  band bg channel 6 \
  password fishbot8888
```

注意：

- **必须 2.4 GHz**（`band bg`），ESP32 上不了 5 GHz；两块 USB 网卡都在 2.4G，通道要错开
  （车 AP 在 1/6/11 的那一个，热点挑另一个）。
- 做热点的电脑要**一直开着、别休眠**（`systemctl mask sleep.target suspend.target` 或改电源设置）。
- 拓扑 B 里对方车不在热点网段也没关系，他们上位机（Orin）连上热点就行；
  **对方的 `device_ip` 是他们下位机的地址（串口/USB），和热点无关**。
- 真要稳，还是带一台 2.4 GHz 小路由器比笔记本当 AP 省心；笔记本当 AP 时
  有些无线网卡的驱动对「客户端互访」支持一般，连不上就先做 `ros2 multicast` 自检（见第 4 节）。

## 4. 两端必须一致的 DDS 设置

```bash
export ROS_DOMAIN_ID=42          # 两台车必须相同，且别和别人的机器人撞（0~101）
export ROS_LOCALHOST_ONLY=0      # 关键：设 1 时只走本机，两车永远收不到对方
```

两台机器的 RMW 实现也要一致（默认都是 `rmw_fastrtps_cpp` 就不用动，
想强制也可以 `export RMW_IMPLEMENTATION=rmw_fastrtps_cpp`）。
路由器上如果开了 **AP 隔离 / 客户端隔离**，必须关掉，否则组播过不去。

连通性自检（一台发、另一台收，收端要能打印出消息）：

```bash
# A 车
ros2 multicast send
# B 车
ros2 multicast receive
```

收不到就先查路由器隔离、防火墙 `ufw`、以及两台机器是不是真的在同一网段。
实在不行再用 `ROS_STATIC_PEERS` / Fast DDS 的 discovery 配置指定对端 IP 兜底。

## 5. 启动

每台车上各起一份，`robot_id` 不同：

```bash
# A 车
ros2 launch fishbot_driver base_laser.launch.py device_ip:=<A车IP>
ros2 launch fishbot_nav2 fishbot_navigation.launch.py
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot1 peer_ids:=robot1,robot2

# B 车
ros2 launch fishbot_driver base_laser.launch.py device_ip:=<B车IP>
ros2 launch fishbot_nav2 fishbot_navigation.launch.py
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot2 peer_ids:=robot1,robot2
```

启动后先在 RViz 里给每辆车 **2D Pose Estimate**，AMCL 开始发 `/amcl_pose`，
`peer_monitor` 才会看到车。RViz 里 `Add → By topic → /peers/poses_viz → PoseArray`
（把 PoseArray 的 Shape 调成 `Arrow`、Shaft Length 设 0.3 更直观）。

参数表（`multi_robot.launch.py`）：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `robot_id` | 必填 | 本车唯一标识，两车不能相同 |
| `peer_ids` | 空 | 场上应有的车（逗号分隔），只用于日志告警 |
| `peers_topic` | `/peers/poses` | 共享话题，两车必须一致 |
| `with_broadcaster` | `true` | 是否广播自己 |
| `with_monitor` | `true` | 是否聚合；同一台 PC 起两份时第二份设 `false` |
| `with_obstacle_cloud` | `true` | 是否把对车画进 `local_costmap` 的障碍层（第 7 节） |
| `peer_radius` | `0.20` | 对车在代价地图里的等效半径（米），宁大勿小 |
| `rate_hz` | `10.0` | 广播/聚合频率 |
| `stale_timeout` | `0.5` | 超过多久没更新就认为对车离线（秒） |
| `map_frame` | `map` | 位姿坐标系 |

也可以不用 launch，单跑节点：

```bash
ros2 run fishbot_multi pose_broadcaster --ros-args -p robot_id:=robot1
ros2 run fishbot_multi peer_monitor     --ros-args -p expected_ids:=robot1,robot2
# 或者用参数文件（节点名要和 yaml 里对齐）：
ros2 run fishbot_multi pose_broadcaster --ros-args --params-file \
  $(ros2 pkg prefix --share fishbot_multi)/config/multi_robot.yaml
```

## 6. 没有第二台车时怎么验证

```bash
# 终端 1：假车 1
ros2 run fishbot_multi fake_peer --ros-args -p robot_id:=robot1 -p x:=1.0 -p y:=0.0
# 终端 2：假车 2（yaw_deg 可选，单位度）
ros2 run fishbot_multi fake_peer --ros-args -p robot_id:=robot2 -p x:=2.0 -p y:=1.5 -p yaw_deg:=-90.0
# 终端 3：聚合
ros2 run fishbot_multi peer_monitor --ros-args -p expected_ids:=robot1,robot2

ros2 topic echo /peers/poses_viz --once      # 应看到 2 个位姿
```

实测结果（本机）：

```text
=== [1] 两车都在线时 /peers/poses_viz 的位姿数（期望 2）
2
=== [3] 单车轮询话题 /peers/robot2/pose
x: 2.0 y: 1.5 z: 0.0
=== [5] 杀掉 robot2 后位姿数（期望 1）
1
=== monitor 摘要
在线车辆 1 辆：robot1(1.00,0.00)
```

用模拟 `/amcl_pose` 验证 `pose_broadcaster`（不需要真车）：

```bash
ros2 run fishbot_multi pose_broadcaster --ros-args -p robot_id:=robot1 &
ros2 topic pub -r 10 /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 3.0, y: -1.0}, orientation: {w: 1.0}}}}"
# 另开终端
ros2 topic echo /peers/poses --once     # robot_id: robot1, frame_id: map, x 3.0 y -1.0
```

## 7. 代价地图里互相避让（已实现）

只广播位姿还不够：两车都跑 nav2 时，`local_costmap` 只认 `/scan` 看到的东西，
另一台车在雷达里往往只是一圈薄回波（车顶/斜面的点被高度过滤掉），规划器很容易
把它当空气直接顶上去。`peer_obstacle_cloud` 把 `/peers/poses` 里的对车位姿膨胀成
**实心圆盘点云**，nav2 的 `voxel_layer` 把它标进代价地图，DWB 规划自然会绕开。

- 圆盘半径 = `peer_radius`（默认 0.20 m），按车身最大外廓取、**宁大勿小**；
- 点间距 `point_spacing`（默认 0.05 m），`peer_radius=0.20` 时一圈下来 64 个点；
- 对车超过 `stale_timeout` 没更新就不再画它，节点改发**空点云**，不再标新格子；
- 旧格子靠雷达的 clearing 射线擦掉，所以点云源用 `clearing: False`——点云不是传感器，
  让它参与 raytrace 会把车与对车之间的真实障碍一起清掉（很危险）；
- 没有对车 / 单车运行时也会按频率发空点云，nav2 收到空点云不报错（实测）。

nav2 侧只需在 `local_costmap` 的 `voxel_layer` 里加一个观测源（仓库已加好）：

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["voxel_layer", "inflation_layer"]
      voxel_layer:
        observation_sources: scan peer_points   # 空格分隔，不能写成逗号
        peer_points:
          topic: /peers/obstacle_cloud
          data_type: "PointCloud2"
          marking: True
          clearing: False          # 不参与 raytrace，旧格子交给 /scan 清
          min_obstacle_height: 0.05
          max_obstacle_height: 1.0
          obstacle_max_range: 100.0  # 点云在 map 系，离 odom 原点可能很远，别被距离过滤
          obstacle_min_range: 0.0
```

对应 `src/fishbot_nav2/params/fishbot_nav2.yaml:214`（`observation_sources: scan peer_points`）
和 `src/fishbot_nav2/params/fishbot_nav2.yaml:225`（`peer_points:` 段）。
**单车运行时没人发这个点云，障碍层就是空的，原来的单车行为一点不变。**

`peer_obstacle_cloud` 已经并入 launch（`with_obstacle_cloud:=true` 默认启动），不用单独起。

实测（本机、无实车；用静态 TF 冒充 `map→odom→base_link`，起 nav2 +
`peer_obstacle_cloud` + `fake_peer(robot2, x=0.8, y=0.3)`，读 `/local_costmap/costmap`）：

```text
[local_costmap.local_costmap]: Subscribed to Topics: scan peer_points
--- costmap: frame=odom 60x60 res=0.050 origin=(-1.45,-1.45)
    对车 (0.8,0.3) -> cell (44,34) 在窗口内
    致命格 (>=99): 119，膨胀格 (50..99): 116
      ......++++++++++.....
      .....++++++++++++....
      ....++++######++++...
      ...++++########+++...
      ...+++##########+++..
      ...++###########++++.
      ...++############+++.
      ...++#############++.
      ...++############+++.
```

（`#`=致命，`+`=膨胀，`.`=空闲）对车所在位置被标成 lethal 并带一圈膨胀，
控制器的 `BaseObstacle` 评分才会真正起作用。

参数（`peer_obstacle_cloud` 节点，launch 只透传前四项，其余用默认值即可）：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `peers_topic` | `/peers/poses` | 多车位姿共享话题 |
| `cloud_topic` | `/peers/obstacle_cloud` | 输出点云，要和 nav2 参数里的 topic 一致 |
| `robot_id` | 空 | 本车 id，用来过滤掉自己的位姿（别把自己标成障碍） |
| `peer_radius` | `0.20` | 对车等效半径（米） |
| `point_spacing` | `0.05` | 圆盘点间距（米） |
| `point_z` | `0.10` | 点的离地高度，落在 costmap 高度范围内即可 |
| `publish_rate` | `5.0` | 点云发布频率（launch 用 `rate_hz`） |
| `stale_timeout` | `0.5` | 对车多久没更新就不再画它（秒） |
| `include_self` | `false` | 是否也画自己（正常不要开） |

现场调参建议：

- `peer_radius` 宁大勿小，但要小于「车道半宽 − 本车半径」，否则窄道里两车互相
  让不开、原地死锁；场地车道约 0.6 m 宽时先用 0.18~0.20 m 试。
- **两台车都要加** `peer_points` 这一段（各车参数互相独立，只有本车的 costmap 避让）。
- `local_costmap` 窗口只有 3 m × 3 m，对车在 3 m 外时不会被标进本车代价地图，
  但那个距离也撞不上；真要更远就把 `local_costmap` 的 `width/height` 调大。
- 现场若发现车「卡住不动」，先在 RViz 看 local costmap 是不是被对车的点云堵住了
  唯一通道，再调 `peer_radius` 或 `inflation_radius`，别急着怪 AMCL。

## 8. 超车协商（已实现）

场地是单车道，超车必须**约定好了再动**，否则两车同时往中间挤就顶死。这里用的
规则来自现场约定：

> 一般由**后车发起超车**；**被超车的那辆减速、保持在原车道让行**；
> **让行时间到了就缓慢加速回正常速度**；双方状态都在**共同的 DDS 域**里广播。

### 8.1 状态机

只有 4 个状态，全在话题 `/peers/overtake`（`fishbot_msgs/PeerOvertake`）上广播，
每辆车只广播“自己”的状态，谁也不会替别人发言：

```
            发现前方同车道有更慢的车
   idle ──────────────────────────────► requesting（后车）
     ▲                                      │ 看到前车 yielding 且 target=我
     │                                      ▼
     │                                  overtaking（后车，开始超车）
     │  对方落后超过 pass_clearance_m        │
     └──────────────────────────────────────┘

   idle ──收到后方同车道车的请求──► yielding（前车减速让行）
     ▲                                      │ 让行满 yield_hold_s / 对方已超过去
     └──── 用 yield_ramp_s 把速度 35%→100% ──┘
```

- **谁算“后车”**：把对车位置投影到本车坐标系，`前后 ∈ (detect_min_gap_m, detect_range_m]`
  且 `|左右| ≤ lane_half_width_m` 才算“同车道、在我后面/前面”。
  横向阈值就是车道半宽，所以弯道里不会把隔壁车道的车误判成同车道。
- **请求带 `request_id`**：后车每次重新发起都 +1，前车只认最新的一次，
  避免上一条残留请求反复触发让行。
- **超时保护**：请求 3 s 没人理就放弃；超车 20 s 没结束也放弃；
  本车定位超过 `stale_timeout` 就退出协商（宁可回到正常行驶，也不拿着过期位姿乱减速）。
- **让行不是急刹**：让行结束用 `yield_ramp_s`（默认 3 s）线性从 35% 回 100%，
  因为场地里前后车贴得近，速度阶跃会直接追尾。

### 8.2 消息 `fishbot_msgs/PeerOvertake`

```text
std_msgs/Header header
string robot_id          # 谁在说
string state             # idle / requesting / yielding / overtaking
string target_id         # 对谁说的（requesting/yielding 时有效）
uint32 request_id        # 后车每次重新发起 +1
float32 speed_scale      # 1.0=全速；让行时 0.35；缓慢加速期间在 0.35~1.0 之间
float32 yield_remaining_s
```

`state` 只有这四个值，`ros2 topic echo /peers/overtake` 一眼就能看出谁在干什么。

### 8.3 参数（`overtake_coordinator`）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `robot_id` | `robot1` | 本车 id |
| `self_pose_topic` | `/amcl_pose` | 本车定位；同一台 PC 起两份时改成 `/robot1/amcl_pose` 这类独立话题 |
| `peers_topic` | `/peers/poses` | 对车位姿来源 |
| `overtake_topic` | `/peers/overtake` | 协商状态广播 |
| `speed_limit_topic` | `/speed_limit` | 让行时发限速的话题（**两车同域时必须改，见 8.5**） |
| `use_speed_limit` | `true` | 只观测不控车时设 false |
| `detect_range_m` | `1.5` | 前方多远的车算“挡路的车” |
| `detect_min_gap_m` | `0.30` | 太近（已经顶上了）不算超车场景 |
| `lane_half_width_m` | `0.35` | 横向多宽算同车道 |
| `request_hold_s` | `3.0` | 请求多久没人应就放弃 |
| `overtake_timeout_s` | `20.0` | 一次超车最长持续多久 |
| `yield_hold_s` | `6.0` | 让行持续多久 |
| `yield_speed_scale` | `0.35` | 让行时压到 35% 速度 |
| `yield_ramp_s` | `3.0` | 让行结束后多久回到全速 |
| `pass_clearance_m` | `0.40` | 对方落后我这么多就算超过去了 |
| `stale_timeout` | `1.0` | 位姿过期多久就退出协商 |

### 8.4 启动

两台车各起一份（`with_overtake` 默认就是 true）：

```bash
# A 车
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot1 peer_ids:=robot1,robot2
# B 车
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot2 peer_ids:=robot1,robot2
```

**同域**（两台车在同一个 `ROS_DOMAIN_ID` 里，第 4 节的常规组网）必须把限速话题分开：

```bash
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot1 \
    speed_limit_topic:=/robot1/speed_limit
```

同时把 `src/fishbot_nav2/params/fishbot_nav2.yaml` 里 `controller_server` 的
`speed_limit_topic` 改成同一个名字（**每台车改成自己的**，见 8.5）。

只想看协商过程、先不真控车：

```bash
ros2 launch fishbot_multi multi_robot.launch.py robot_id:=robot1 use_speed_limit:=false
```

### 8.5 ⚠️ 同一个 DDS 域下 `/speed_limit` 会串

nav2 的 `controller_server` 只有一个参数 `speed_limit_topic`（默认相对名
`speed_limit` → 全局 `/speed_limit`），两辆车都发这个消息就**互相覆盖**：
让行的那辆刚压到 35%，对车（正常行驶）马上又把它顶回 100%，超车根本停不下来。

三种处理，按现场情况挑：

1. **推荐：一车一个话题**（改动最小、不动 nav2 结构）
   - 两车的 launch 分别传 `speed_limit_topic:=/robot1/speed_limit`、
     `/robot2/speed_limit`；
   - 把 `fishbot_nav2.yaml` 的 `controller_server.speed_limit_topic` 也改成同名
     （yaml 在各车自己的机器上，本来就允许不同）。
2. **nav2 整体上 namespace**：`fishbot_navigation.launch.py` 已支持
   `use_namespace:=true namespace:=/robot2`，此时相对名 `speed_limit` 自动变成
   `/robot2/speed_limit`，yaml 不用改；但 `/scan`、`/odom`、`/cmd_vel` 等也一起被改名，
   驱动和 RViz 要同步改 remap，动静大。
3. **单机演示只有一个真实的 nav2**（另一台是假车）：保持默认 `/speed_limit` 即可。

> 实现上做了一层兜底：本车**满速且没有待恢复的限速时完全不发** `/speed_limit`，
> 所以正常行驶的车不会去覆盖正在让行的车；只有真正在让行/加速的那几秒才会发，
> 把串话的窗口压到最小。

### 8.6 本机验证过什么

| 验证 | 结果 |
| --- | --- |
| 双车场景脚本（两车 0.2 m 前后、`robot2` 追到 `robot1` 后面） | `robot2` 置 `requesting`，`robot1` 转 `yielding` 限速 35%，日志 `减速让行：限速到 35%，让行 6.0s` |
| 让行结束 | `robot1` 按 3 s 斜坡 35%→100%（实测 44/67/89/100），日志 `用 3.0s 缓慢加速` |
| 超车完成 | `robot2` 在对方落后 0.60 m 后回 `idle`，日志 `已超过 robot1（落后 0.60m），结束超车` |
| 角色互换 | 把两车位置对调后，原本的前车变成请求方、后车变成让行方，说明判角色只按几何、写死不了 |
| nav2 真的按 `/speed_limit` 减速 | 实跑 `controller_server`：`/cmd_vel` 从 `0.246` 掉到 `0.062`（约 25%，`SpeedLimit.percentage` 语义按最大速度百分比缩放）再加回 0 |
| 定位中断 | 停止发 `/amcl_pose` 后 1 s 内退出协商、不再发限速，避免拿过期位姿乱减速 |

### 8.7 现场注意事项

- **两车都要先有稳定定位**（AMCL `map` 位姿）再开协商：`self_pose_topic` 没数据时
  协商直接不进（这是故意的）。
- 车道半宽 `lane_half_width_m` 要和现场车道对齐；太大会把隔壁车道的车当同车道，
  太小会漏判（两车横向本来就会漂）。
- 让行是“减速 + 保持车道”，**不是变道**：本车不会自己往旁边打方向，
  所以现场要求车道本身留够宽度。
- 真车验证建议先用 `use_speed_limit:=false` 空跑一遍，看 `/peers/overtake` 的
  状态切换顺序对，再开 `use_speed_limit:=true` 上路。

## 9. 下一步（还没做）

- 位姿融合：目前直接用各车 AMCL 的 `map` 位姿，场地大、特征少时 AMCL 可能跳变，
  后续可加异常位姿过滤（跳变检测、速度上限）。
- 让行结束后如果后车还没超过去（比如被障碍物卡住），现在是「到点就加速」；
  更完善的做法是等对方 `overtaking` 状态消失再加速。
- 多车（>2）时 `/peers/overtake` 的仲裁还是两两协商，三车同场需要加一层
  全局调度（名额/优先级），目前没做。

## 10. 障碍物停车 / 红绿灯停车（已实现）

两个节点，速度全走一个"阀"：

```
nav2 / 遥控 --/cmd_vel--> safety_guard --/cmd_vel_filtered--> base_driver
camera --/image--> traffic_light_detector --/traffic_light--> safety_guard
```

**`safety_guard`**（`fishbot_multi/safety_guard.py`）

| 参数 | 默认 | 含义 |
|---|---|---|
| `front_half_angle_deg` | 40 | 只看正前方 ±40° |
| `block_distance` | 0.45 | 该距离内有障碍就停（米） |
| `min_obstacle_points` | 3 | 至少 3 个点算真障碍，滤单点噪声 |
| `obstacle_hold_sec` | 0.4 | 触发后保持停 0.4 s，防抖 |
| `cmd_timeout` | 0.5 | 上游超 0.5 s 没发速度就发零 |
| `stop_on_red` | true | 红灯是否强制停 |

停机时向 `cmd_out_topic` 发零速；同时把原因发到 `/safety_state`
（`CLEAR` / `STOP_OBSTACLE` / `STOP_RED_LIGHT`）。

**`traffic_light_detector`**（`fishbot_multi/traffic_light_detector.py`）

- 订阅相机 `/image`（480×320 bgr8，12.4 Hz），HSV 找最大红/绿色块；
- 红跨 0°，用 `[0,10] ∪ [170,180]`，绿用 `[40,85]`；
- 面积 ≥ `min_area_px`（默认 250 px）才算看见，连续 `stable_frames`（默认 4）帧
  一致才切换，输出 `RED` / `GREEN` / `UNKNOWN` 到 `/traffic_light`。

**启动**

```bash
# 车端：让 base_driver 的颜色话题换成过滤后的
ros2 launch fishbot_driver base_laser.launch.py cmd_vel_topic:=/cmd_vel_filtered
# 本机（camera:=true 会同时拉相机，占 UDP 8887）
ros2 launch fishbot_multi safety.launch.py camera:=true device_ip:=192.168.4.1
ros2 topic echo /safety_state
ros2 topic echo /traffic_light
```

**已用合成数据验证过**（2026-12-17）

- 前方 5 个点 0.30 m：`/safety_state` → `STOP_OBSTACLE`，`/cmd_vel_filtered`
  输出 0；清除后恢复透传 0.2 m/s；
- 合成 40 px 红/绿圆图：`UNKNOWN→RED`、`RED→GREEN`、`GREEN→UNKNOWN`
  各在 ~0.5 s 内切换。

**现场注意**

- 灯要够大、够亮：40 px 直径（480×320 下）大约就是 250 px²；太远会漏检，
  可把 `min_area_px` 调小，或把灯挪近；
- 相机曝光过强会把红看成白，HSV 的 V 下限（90）可再调；
- 车端 `base_driver` 必须用 `cmd_vel_topic:=/cmd_vel_filtered` 启动，否则安全
  闸形同虚设；不改的话车只认 `/cmd_vel`。
