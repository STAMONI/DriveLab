# fishbot_tasks —— 场馆场景任务

> 说明（2026-12-22 现场）：施工区借道暂不进入展示范围，`construction` 任务与 `construction_preview` 代码保留备用，
> 现场只需接驳 / 取送货 / 坡道三个场景；锥体多边形等现场更新后仍可照下面说明修改 `zones.construction`。


把「车在这块场地要干的活」做成数据驱动的任务包：接驳、取送货点名停车、
施工区借道、上下坡限速。场景改了改 YAML，不用改代码。

```text
config/missions.yaml          任务/地标/障碍区（现场唯一要改的文件）
fishbot_tasks/mission_spec.py 读 YAML + 严格校验（写错立刻说哪一行哪个字段）
fishbot_tasks/planner.py      YAML → 步骤（切环线、插停车点、绕施工区、进出车位）
fishbot_tasks/geometry.py     切路径/重采样/借道绕行（纯 Python，可单测）
fishbot_tasks/mission_runner.py  执行步骤：nav2 NavigateThroughPoses + 精确停车/掉头/直行
fishbot_tasks/slope_guard.py  /imu 俯仰 → 限速；坡上给动力不走报“卡住”
fishbot_tasks/construction_preview.py  只算不发车，RViz 看绕行路径与锥体范围
fishbot_tasks/landmark_capture.py      RViz 点一下采集地标 → landmarks_captured.yaml
```

## 四个场景任务

| mission | 干什么 | 关键参数 |
| --- | --- | --- |
| `shuttle` | **接驳（默认）**：最左横车位（CAD「接驳车位」）倒车入位：先到南侧车道对准点，原地转成车头朝外，倒车 0.44 m 进车位，停 10 s，直行开出，转回外环逆时针一圈 | `park_side` 的 `slot`/`front`/`dwell`（`depth` 默认取两点距离） |
| `shuttle_slot_1/2/3` | 顶部 1/2/3 号竖车位接驳：到车位正前对准点，原地转 102.4°，直行 0.70 m 进车位，停 10 s，倒车出位，转回环线跑一圈 | `park_in_slot` 的 `slot`/`depth`/`dwell` |
| `lap_slot_3` | **演示主任务**：车摆在 3 号充电位（车头朝位内 102.4°）→ `/odom` 倒出 0.70 m → 外环逆时针 → 横车位倒车入位停 10 s → 上方左小环岛 2 s → 坡道 → 长方体 5 s → 上方右小环岛 2 s → 回 3 号位停 2 s | 整条 20 步，见 `missions.yaml` |
| `delivery` | 取送货：沿外环跑一圈，经过右下角长方体停 5 s，经过上方两个小环岛各停 2 s | `stop_at` 三条 |
| `construction` | 施工区借道：在 `constr_in`~`constr_out` 之间往外侧让出 0.40 m 绕过锥体，限速 0.12 m/s | `zones.construction` 的 `polygon`/`borrow`/`ramp` |
| `slope` | 上下坡：环线一遍，走坡时由 `slope_guard` 按俯仰角压速度 | `slope_mode: true` + slope_guard 参数 |

车不能停进车位格子里：CAD 的停车位线把每个车位围成孤立 free 岛（闭合轮廓 / 入口虚线），
nav2 planner 在格子里规划不出来。所以接驳走「对准点 + 原地转 + `/odom` 直行/倒车」这套机械动作，
不交给 planner：

- 竖车位 `park_in_slot`：车头朝位内（102.4°）**直行进位**，停 dwell 秒，倒车出位；
- 横车位 `park_side`：车头朝外（对准方向 + 180°）**倒车入位**，停 dwell 秒，直行开出，
  再转回外环车道方向。`slot_side` (1.659,0.718) 是车位中心、`slot_side_front` (1.667,0.275)
  是南侧外环车道对准点，默认倒车深度 = 两点距离 0.44 m。

## 坐标从哪来

`map` 坐标系。`cad map/routes/lane_route.json` 是 CAD 内部坐标（**厘米**），
到 `map` 的变换由 `fishbot_nav2/maps/` 的建图脚本给出：

```text
θ = 12.40°，t = (0.585, -3.573) m
x_map = 0.585 + (x_cad·cosθ − y_cad·sinθ)/100
y_map = -3.573 + (x_cad·sinθ + y_cad·cosθ)/100
```

任务里现有地标都按这个公式算。**CAD 是理想尺寸，现场摆放有误差**，所以：

- 停车点：`roundabout_top_left/right` 写的是**环岛顶侧车道上的停车点**（离岛中心 0.6~0.7 m），
  `cuboid` 写的是长方体中心（车停在它西侧车道点，0.91 m 外），planner 取最近车道点；
- 锥体区：`zones.construction.polygon` 现场量；
- 车位：`slot_N`（车位里侧对准点）和 `slot_N_lane`（车道上的对准点）。

**2026-12-22 已按现场新扫图融合后的导航图校准**（`missions.yaml` 现有默认值）：车位取顶部
三个车位框中心 `(3.876,1.205)/(4.208,1.278)/(4.550,1.353)`、yaw 102.4°；`slot_N_lane`
保留 CAD `mission.json` 的车道点 `(4.021,0.499)/(4.353,0.572)/(4.705,0.649)`；最左横车位
`slot_side` `(1.659,0.718)`、对准点 `slot_side_front` `(1.667,0.275)`；两个小环岛
停车点 `(1.080,0.150)`（取货点A 顶侧）与 `(4.850,0.940)`（送货点B 顶侧）；`cuboid`
`(5.260,-1.136)`；`ramp` `(5.59,-1.88)`。`charge_relocalizer` 的 dock 同步改为 3 号充电位
`(4.550,1.353,102.4°)`。

现场采集工具：RViz 里 Add → `Publish Point`，先给名字再点地图：

```bash
ros2 run fishbot_tasks landmark_capture --ros-args \
  -p output_file:=$PWD/src/fishbot_tasks/config/landmarks_captured.yaml
ros2 topic pub -r 1 /landmark_capture/name std_msgs/msg/String "{data: roundabout_top_right}"
# 然后在 RViz 点地图，文件里就多一条 roundabout_top_right
```

采集只写 `landmarks_captured.yaml`，不会动带注释的 `missions.yaml`；
跑任务时加 `landmarks_file:=...`，同名地标会覆盖默认值。

## 用法

先起导航（别和建图同时跑），给好初始位姿，再起任务：

```bash
# 只看计划，不连 nav2、不动机器人
ros2 launch fishbot_tasks tasks.launch.py mission:=delivery dry_run:=true

# 实跑（默认 dry_run:=false）；演示主任务：车摆在 3 号充电位朝位内（102.4°）
ros2 launch fishbot_tasks tasks.launch.py mission:=lap_slot_3

# 只看 lap_slot_3 的计划
ros2 launch fishbot_tasks tasks.launch.py mission:=lap_slot_3 dry_run:=true

# 施工区预览（默认 mission:=construction）：RViz 看红色锥体区、灰色原路、绿色借道路径
ros2 launch fishbot_tasks tasks.launch.py preview:=true

# 地标覆盖
ros2 launch fishbot_tasks tasks.launch.py mission:=delivery \
  landmarks_file:=$PWD/src/fishbot_tasks/config/landmarks_captured.yaml
```

`mission_runner` 订阅 `/amcl_pose`（Reliable+TransientLocal，单次模式也能先取到位姿）、
`/odom`、`/traffic_light`；发 `/mission/path`、`/mission/status`；动作客户端用
`/navigate_through_poses`。服务：

```bash
ros2 service call /mission_runner/start std_srvs/srv/Trigger
ros2 service call /mission_runner/cancel std_srvs/srv/Trigger
```

导航失败（nav2 返回非 SUCCEEDED）会零速停车并把状态置 `FAILED`，停在那等人。

## 坡道限速（重要：Humble 没有 speed limit filter）

`slope_guard` 用 `/imu` 的俯仰角算速度比例（5° 开始限，15° 限到 40%），
同时检测「坡上给了动力但 `/odom` 不走」——连续 1.5 s 就打 ERROR 日志 `STALL`，
提示动力不足/打滑，不会自己乱加速。

`/speed_limit` 消息在 **Humble** 里字段是 `percentage: bool` + `speed_limit: float64`，
而且当前 nav2 版本**没有 speed limit filter**，所以只发 `/speed_limit` 不生效。
要真限速，用速度闸门模式：

```bash
ros2 launch fishbot_tasks tasks.launch.py mission:=slope \
  slope_gate_input:=/cmd_vel_filtered slope_gate_output:=/cmd_vel_slope
# base_driver 的 cmd_vel_topic 指到 /cmd_vel_slope
```

这时候 `/cmd_vel_filtered` 的每一条 Twist 都会乘上当前比例再发出去（线速度、
角速度同比例缩放，保持曲率）。

坡面被雷达当障碍这件事软件侧不硬改：建图时坡道贴片可能在 costmap 里变成假障碍，
现场要么把坡道贴片地图擦掉，要么给坡道单独开一段绕开障碍层的局部代价地图。

## 校验

```bash
cd src/fishbot_tasks
python3 -m pytest test -q          # 33 项：几何/规划/YAML 校验/坡道逻辑
colcon build --symlink-install --packages-select fishbot_tasks
```

离线已验：

- 全部 8 个 mission 的 `dry_run` 计划都打得出来（`lap_slot_3` 20 步：
  倒出位 → 外环 3.05 m → 横车位倒车入位停 10 s → 左小环岛 2 s → 6.88 m → 长方体 5 s →
  6.49 m → 右小环岛 2 s → 回 3 号位；`delivery` 一圈 17.2 m 分四段、三处停车顺序正确；
  `construction` 借道 2.93 m、最小净距 0.17 m；`shuttle` 横车位 7 步齐全）；
- `construction_preview` 发 `/mission/path`（51 点）+ `/construction/markers`（区/原路/借道三条线）；
- `slope_guard` 喂 30° 假 IMU 时 0.20 m/s 指令 → 0.08 m/s，`/speed_limit` 40%；
- `landmark_capture` 点一下能写 YAML 并追加。

**没做真车验证**：上面全是软件层。现场第一件事是 `dry_run:=true` 对着 RViz 核一遍
路径，再低速试 `delivery`，最后才试接驳。

## 现场要调的三个旋钮

1. `zones.construction.polygon`：锥体四角（map 坐标），摆好锥体后用 RViz `Publish Point`
   采四角，借道方向不对就调 `borrow`（往外让多少）和 `ramp`（多长距离内让出去）。
2. `slot_1/2/3` + `slot_1/2/3_lane`：车位里侧对准点和车道对准点（已按新图车位框校准）；
   `depth` 是车头到停放位的距离（现在按 0.70 m 估的，车位框深约 0.74 m）。
3. 坡道：`slope_guard` 的 `pitch_offset_deg`（IMU 装歪了就校零）、`start_deg`/`full_deg`
   （坡度阈值），以及 `stall_*`（卡住判据）。坡道 2026-12-22 现场确认在**底部车道正中间**
   （map (5.59,-1.88)，CAD (5.25,0.6)，见 `landmarks.ramp`），先上坡紧接着下坡；
   2D 激光扫不到坡面，导航图里不画障碍。底部车道左段（轮滑场地下方）也可通行。

## 已知限制

- 未上真车；`depth 0.70 m`、停车时长、限速值都是按 CAD 和常识拍的，现场要改。
- 借道是「沿车道法向往外让」，不换到对向车道；对向有车时靠 `fishbot_multi` 的
  超车/让行协调，不在这包里。
- 横位接驳假设车位在环线上方横置、进出都是直线；斜列/侧方停车要另加动作。
- 红绿灯只在 `wait_light` 步骤里用（订阅 `/traffic_light` 等 GREEN），本场景的
  `delivery` 没放这一步；要不要插、插哪，看流量安排。
- `lap_slot_3` 的起点假设车在 3 号充电位里、车头朝位内（yaw 102.4°）；
  若停车方向相反，把第一步 `drive: -0.70` 的符号对调，其余不变。