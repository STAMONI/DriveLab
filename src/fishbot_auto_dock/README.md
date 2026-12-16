# FishBot independent auto dock

This package adds a separate ROS 2 node. It does not alter the existing driver,
SLAM, or Nav2 packages. It uses the current driver's `/scan` (`LaserScan`),
`/odom` (`base_footprint`), and `/battery` (`BatteryState`) interfaces. The
existing `base_link -> laser_link` TF is used at every scan timestamp.

The landmark is an **inward V** with two 4.7 cm walls and an 8.1 cm opening.
Its theoretical depth is about 2.38 cm. Detection requires the apex to be
farther from the lidar than the opening, rejects a flat wall, and assumes the
landmark is behind `base_link`. The `/docking/detection` pose is in `base_link`;
its origin is the opening midpoint and its +x axis points into the recess.

During precision docking, `SEARCHING` turns the robot in place at
`search_angular_speed_rps` until it finds three consistent detections in odom,
or stops with a failure after `search_max_rotation_rad` (one revolution by
default). The robot center is then projected onto the outward V centerline.
Nav2 approaches this point (`CENTERING`); the docking node uses fresh laser
scans and low-speed forward motion to finish within 3 cm
(`CENTERLINE_TRIMMING`). It then rotates in place so the rear faces the dock
(`ALIGNING`) before reversing. The projection must lie outside the dock and
within `max_centerline_shift_m` (30 cm by default). Keep `detect_only:=true`
for inspection; actual search motion requires launching with
`detect_only:=false` and starting a docking run.

## Build and inspect without motion

For the integrated staging-navigation run, use
`ros2 launch fishbot_auto_dock auto_dock_test.launch.py`. This launch uses
`config/nav2_dock.yaml` so the short-move progress and goal settings apply only
to this run. The original `fishbot_nav2` parameters are unchanged. See
`TESTING.md` in this package for the full procedure.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select fishbot_auto_dock
source install/setup.bash
ros2 launch fishbot_auto_dock auto_dock.launch.py
ros2 topic echo /docking/detection
```

The launch defaults to `detect_only:=true`. In this mode the node does not
create a velocity publisher. In RViz, display `/scan`,
`/docking/detection` (Pose), and `/docking/markers` (MarkerArray) with fixed
frame `base_link` or `map`. Place the robot behind the open face of the recess
and check that the marker follows it steadily from the intended staging pose.
For the persistent dock pose, add a separate MarkerArray display on
`/docking/locked_markers` and set RViz Fixed Frame to `odom`; this marker stays
at the locked dock location while the robot moves. `/docking/markers` remains
the live `base_link` detection and can blink when scans miss the V.
If no marker appears, inspect the TF, scanner height, laser minimum range,
angular resolution, and the ROI/tolerances in `config/dock.yaml`. A stationary
real scan recorded on 2026-10-04 contained the recess near base-frame
`(-0.102, -0.085)`; after correcting the ROI, approximately 54% of its frames
matched the V template. That first scan alone did not establish the contact pose.
The final contact pose was subsequently measured from 30 stable detections
while `/battery` reported status `1` and approximately `+1.93 A`. The stored
base pose in the dock frame is `(-0.124947, -0.033746, 2.713954436)`;
maximum sample deviations were 0.011 m and 0.070 rad. Motion remains untested.

## Calibrate and enable motion

1. With power safely controlled, position the robot where the rear contacts
   actually charge. Read the `base_link` pose relative to the detected dock
   frame and enter `target_base_x_m`, `target_base_y_m`, and
   `target_base_yaw_rad` in `config/dock.yaml`. For rear entry, x is negative
   and yaw is approximately pi; example coordinates from another robot must
   not be copied. Set `calibrated: true` only after checking the RViz pose and
   measuring that final contact pose.
2. Verify `/battery.power_supply_status` is `1` when this robot charges and
   differs when it does not. Adjust `charging_status_value` only if firmware
   uses a different value.
3. Save the **robot's staging pose**, not the charger's pose, in `map`.
   Place it behind and approximately aligned with the dock, close enough that
   the target is within `max_reverse_distance_m` after Nav2 arrives. With the
   robot stationary at that point, run `ros2 run fishbot_auto_dock
   save_staging_pose` from the workspace root.
   The node loads the saved pose at startup; `/docking/staging_pose` can still
   override it for the current run. The site map, map server, AMCL, and a valid
   `map -> base_link` TF must be available. In RViz use **2D Pose Estimate**
   to initialize localization; an action named `/navigate_to_pose` alone does
   not establish a usable map pose.
4. Ensure no other controller issues velocity commands during precision
   docking. Start the existing driver, TF publisher, and Nav2 separately. Then
   launch this package with `detect_only:=false` and call `/docking/start`.

The save command also publishes the new pose to a running docking node when
present. Restart the docking launch if the command reports no subscriber.
You can then start docking without publishing a staging pose manually:

```bash
ros2 launch fishbot_auto_dock auto_dock.launch.py detect_only:=false
```

In another terminal, with the same ROS environment:

```bash
ros2 service call /docking/start std_srvs/srv/Trigger '{}'
ros2 topic echo /docking/status
ros2 service call /docking/cancel std_srvs/srv/Trigger '{}'
```

The optional override topic and services are `/docking/staging_pose` (`PoseStamped`),
`/docking/navigate_to_staging`, `/docking/start`, and `/docking/cancel`
(`Trigger`). `navigate_to_staging` tests only the saved Nav2 goal and does not
require contact-pose calibration. `start` runs full docking and requires
calibration. The status topic is a latched `String`. `start` acknowledges
request submission; monitor the status for `NAVIGATING`, `STAGING_REACHED`,
`SEARCHING`, `CENTERING`, `CENTERLINE_TRIMMING`, `ALIGNING`,
`REVERSING`, `WAITING_FOR_CHARGE`, `CHARGING`, or `FAILED`. The second Nav2
goal approaches the projected centerline point. The docking-only Nav2 profile
uses a 10 cm position tolerance; the local laser-guarded trim then centers the
robot before rear alignment. A stale
scan, obstacle in the swept robot footprint, or excessive centerline shift
stops the robot. If live detections indicate the dock has moved by more than
6 cm or 0.25 rad, three mutually consistent detections within 3 seconds update
the locked pose and approach target. Initial locking also requires three
consistent detections within 3 seconds. Missing odometry, lateral error,
reverse distance, timeout, and absent charge feedback stop the robot and
report failure. There is no automatic retry.

When the separate `fishbot_charge` stack is running, its velocity arbiter
forwards `/cmd_vel` only in NORMAL mode. This node watches
`/fishbot_charge/control_mode` and refuses to start if that stack owns velocity
control. Precision commands enter Nav2's `/cmd_vel_nav` input; its velocity
smoother forwards them to `/cmd_vel`. Keep other velocity clients idle during
precision docking. The node waits for its
own Nav2 goal result before sending motion.

## Offline checks

After sourcing ROS 2 and this workspace's `install/setup.bash`, run
`python3 src/fishbot_auto_dock/test/run_checks.py` from the workspace root.
These checks ray-cast 450-beam scans and exercise
Nav2 handoff and failure states with a fake action client. They do not drive
the robot.

## 实车检测与标定（中文）

**先保持 `detect_only:=true`，此模式完全不发布 `/cmd_vel`。** 启动已有的
底盘驱动和 `base_link -> laser_link` 静态 TF（如尚未启动，可单独运行
`ros2 run fishbot_bringup tf_pub`），再运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_auto_dock auto_dock.launch.py
```

先从桩前约 30–60 cm 检查 `/docking/detection` 是否稳定输出，并在 RViz
核对 `/docking/markers` 是否贴合凹槽内壁。如果没有检测结果，先不要启动运动；
需确认激光扫描平面确实切到凹槽的两条内壁。两边各 4.7 cm、开口 8.1 cm，理论凹深约 2.38 cm；实际分辨率与安装高度会直接影响检测。

已有一段静止实测录包显示目标小 V 位于 `base_link` 约
`(-0.102 m, -0.085 m)`，因此当前 ROI 的最大 x 已设为 `0.0 m`。
这仅说明雷达能在该位置看到目标，不是充电接触位置的标定值。

新一轮实机充电标定已写入 `config/dock.yaml`：
`x=-0.124941 m`、`y=-0.040623 m`、`yaw=2.725496524 rad`。
采集了 30 帧，最大位置偏差 0.006 m、最大朝向偏差 0.040 rad；
`/battery` 状态为 `1`，电流约 `+1.94 A`。旧结果
`(-0.124947, -0.033746, 2.713954436)` 仅供对照。
新标定仍需单独记录桩前 `map` 导航位姿。

尚未接通充电时，可运行 `ros2 run fishbot_auto_dock calibrate --geometry-only`
检查 30 帧轮廓是否稳定。这只输出当前机器人相对凹槽的位姿，**不是**最终
充电位姿，不能写入配置。

**标定最终停靠位姿：**人工把机器人放在已经实际充电的位置，保持底盘静止、
检测节点仍以只检测模式运行，然后在另一个终端执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /battery --once
ros2 run fishbot_auto_dock calibrate --timeout 45
```

标定工具仅在 `/battery.power_supply_status` 连续报告 `1`（充电）时收集
30 帧 `/docking/detection`；它会输出 `target_base_x_m`、
`target_base_y_m`、`target_base_yaw_rad` 和帧间抖动。如果实机充电状态
不是 `1`，先记录充电与未充电时的状态值，再使用
`--charging-status <已确认的充电值>`。位置或角度抖动超限时工具拒绝标定。

确认结果合理后，可以让工具直接写入新包配置：

```bash
ros2 run fishbot_auto_dock calibrate --timeout 45 --write \
  --config "$PWD/src/fishbot_auto_dock/config/dock.yaml"
colcon build --packages-select fishbot_auto_dock
source install/setup.bash
```

运行 `--write` 前请在本工作区根目录。写入后工具会设置
`calibrated: true`，并仅修改该配置中的三个最终位姿值。重新构建后，
先在 `detect_only:=false` 下不触发 `/docking/start`，核对参数和桩前位姿；
再从可随时停机的位置进行低速实车试验。桩前 `map` 位姿还需现场指定，
它是导航目标，不是最终接触位置。
如果人工抬动或推移机器人，放置到桩前后应重新在 RViz 设置
**2D Pose Estimate**，核对 `map -> base_link` 随机器人实际行驶而更新。
不能把人工移动前的 TF 数值用作新的桩前目标。导航目标应在确定地图定位
正常、机器人位于桩前目标位置时读取。
若 `/navigate_to_pose` 存在但 `map → base_link` TF 不存在，先确认
`/map_server` 与 `/amcl` 已启动并为 active，再在 RViz 用 **2D Pose Estimate**
设置机器人的初始位姿。新包在缺少该 TF 时会拒绝 `/docking/start`。

`auto_dock_test.launch.py` 会启动 `localization_refiner`：每次在 RViz 设置
**2D Pose Estimate** 后，在激光正常到达时以约 1 秒间隔请求最多 20 次 AMCL
无运动更新，30 秒超时后停止，让静止机器人也能继续更新定位。辅助节点接入
已有 AMCL 时也会执行一次更新。仍应检查固定墙面贴合后再导航。
旧命令 `ros2 launch fishbot_nav2 auto_dock_test.launch.py` 已兼容转到新包入口，
加载 `config/nav2_dock.yaml`。

车尾对准阶段使用独立阈值 `rear_heading_tolerance_rad: 0.05`（约 2.9°）和
`rear_heading_exit_tolerance_rad: 0.07`（约 4° 的停稳退出阈值）。原有
`heading_tolerance_rad` 继续用于中心线行驶和近距离目标修正。
进入倒车前和倒车中的横向保护统一在充电桩坐标系内计算最终标定目标与
机器人中心的侧向差，日志为 `dock lateral error`。车身朝向改变不会把
纵向距离投影成保护检查中的横向偏差；真正超限时先停车，再进行其他动作。

倒车保护回归覆盖：约 10° 的误差不得进入倒车；不同机器人朝向与桩朝向下
的横向保护一致性；近距离修正前真实侧向超限停车。离线检查共 25 项：

```bash
ROS_DOMAIN_ID=117 PYTHONPATH=src/fishbot_auto_dock:$PYTHONPATH python3 src/fishbot_auto_dock/test/run_checks.py
```

从工作空间根目录、加载 ROS 环境后执行；独立 domain 应未被实车使用。
此修复尚未自动执行实车倒车，需要重启节点后现场验证。

如果当前只有底盘驱动和静态 TF、没有 `/map_server` 与 `/amcl`，且已确认
`src/fishbot_nav2/maps/fishbot_map.yaml`（融合图：SLAM 实测挡板 + CAD 车道） 与现场地图一致，可以单独启动 Nav2：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  map:="$PWD/src/fishbot_nav2/maps/fishbot_map.yaml" \
  params_file:="$PWD/src/fishbot_auto_dock/config/nav2_dock.yaml" \
  use_sim_time:=false autostart:=true
```

这条命令应从本工作区根目录执行，且不再启动第二个底盘驱动或 `tf_pub`。
地图服务与 AMCL 都为 `active` 后，在 RViz 给出当前机器人初始位姿，
确认 `ros2 run tf2_ros tf2_echo map base_link` 持续输出变换，再提供桩前
`map` 位姿。若现场不是这张地图，须先使用对应地图，不能套用上述路径。

如果标定工具没有收集到 30 帧，请录制数据供分析：

```bash
ros2 bag record -o dock_calibration_bag \
  /scan /battery /tf /tf_static /odom /docking/detection
```

在已充电位置录制至少 15 秒；若可能，再录制未充电时约 5 秒的
`/battery` 输出。将整个 `dock_calibration_bag` 文件夹打包提供，
并附上 `ros2 topic info /scan -v` 的输出。无实测数据时，不能可靠地
替实机填写最终停靠位姿。
