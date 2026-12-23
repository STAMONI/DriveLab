# 遥控示教录制 + 闭环回放 + 豆包多模态红绿灯识别 + 实时语音交流

独立于 `src/` 的一套演示脚本，基本零额外 pip 依赖（ROS 2 Humble 自带库 + cv2/numpy + Python 标准库）。
**不需要修改或重新编译 `src/`**，所有文件都在 `demo_teach/` 下。
（只有实时语音桥接需要额外 `pip3 install websockets`，见第 8 节。）

| 文件 | 作用 |
|---|---|
| `doubao_vision.py` | 豆包多模态红绿灯识别 `recognize_traffic_light()`、本地 HSV 备选、`ros_image_to_bgr()` |
| `teach_recorder.py` | 遥控示教录制（单键打事件点，自动补 dwell，保存 JSON） |
| `teach_player.py` | 示教闭环回放 + 15 秒循环调度器（Pure Pursuit、事件等待、红绿灯识别） |
| `test_doubao_light.py` | 独立验证豆包红绿灯识别（`--image` 或 `--ros-topic /image`） |
| `doubao_config.env` | 豆包两把密钥的配置文件（火山方舟视觉 Key 与 Seeduplex 语音 Key，**严禁混用**） |
| `doubao_voice_bridge.py` | Seeduplex 3.0 实时全双工语音桥接：`audio/mic` ⇄ 豆包 WebSocket ⇄ `audio/spk` |
| `README.md` | 本文件：现场一步步启动命令 |

---

## 0. 现场前先看清几件事

- **终端**：每条命令一个终端；先 `cd` 到工作空间根目录（下文的 `$WS` 就是它）。
- **一次只起一套导航**，别和 `slam_toolbox` 同时跑（都发 `map→odom`）。
- **必须给初始位姿**（RViz 的 `2D Pose Estimate` 或命令行），否则定位会随机收敛到场地另一头。
- 所有脚本都能直接 `python3 demo_teach/xxx.py` 运行，不需要 `colcon build`。
- `--pose-source tf`（默认）查 `map -> base_link`；`--pose-source odom` 订阅 `/odom`，
  但 `/odom` 是开机累计里程、不能当绝对位姿，只适合快速试跑。

```bash
cd ~/DriveLab-roscar          # 你的工作空间根目录
source /opt/ros/humble/setup.bash
source install/setup.bash     # 需要 /amcl_pose、/scan 等包时
```

---

## 1. 底盘 + 雷达

```bash
ros2 launch fishbot_driver base_laser.launch.py
```

验证（另开终端）：

```bash
ros2 topic hz /scan             # ≈10 Hz
ros2 topic echo /odom --once    # 有数字
```

> 报 `Address already in use` = 上次驱动没退干净：`ss -lunp | grep 8888` 找到 pid 后 `kill -9`。

> 音频话题（`audio/mic`、`audio/spk`）由 `fishbot_driver` 的 `audio_driver` 节点提供，
> `base_laser.launch.py` 里**只有 `base_driver`（底盘+雷达）**，没有音频。
> 要做实时语音交流（第 8 节）时要另起音频驱动：
> `ros2 run fishbot_driver audio_driver --ros-args -p device_ip:=192.168.4.1`（或直接 `ros2 launch fishbot_driver fishbot_driver.launch.py`，它同时起底盘+相机+音频）。

---

## 2. 导航定位（AMCL + Nav2）

推荐用非组合式一条命令（同时起 `tf_pub`、导航、RViz）：

```bash
ros2 launch fishbot_nav2 lane_map_navigation.launch.py rviz:=true
```

> 也可以分开：`ros2 run fishbot_bringup tf_pub --ros-args -p laser_yaw_deg:=158.0`
> 再 `ros2 launch nav2_bringup bringup_launch.py map:=... params_file:=... use_sim_time:=False autostart:=True use_composition:=False`。

**给初始位姿（必做）**：RViz 工具栏点 `2D Pose Estimate`，在地图上按车实际位置拖出朝向。

验证：

```bash
ros2 run tf2_ros tf2_echo map base_link        # 应持续输出变换
ros2 topic echo /amcl_pose --once              # covariance xy 方差 < 0.02
```

---

## 3. 相机（红绿灯识别用）

```bash
ros2 launch fishbot_driver camera_only.launch.py device_ip:=192.168.4.1 port:=8887
```

验证：

```bash
ros2 topic hz /image             # ≈10~20 Hz
ros2 run rqt_image_view rqt_image_view
```

---

## 4. 远程遥控

### 4.1 键盘遥控

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

常用键：`i` 前进、`,` 后退、`j` 左转、`l` 右转、`k` 停、`q`/`z` 加减速（`x` 更慢）。
按 `Ctrl+C` 退出。

### 4.2 蓝牙手柄直连遥控（推荐）

手柄**直连小车底盘固件的蓝牙**，遥控指令由固件解析，**不经过 ROS 2 的 `/cmd_vel`**（车上只留着 `fishbot_driver` 等订阅者）。因此：

- **不需要开 `teleop_twist_keyboard`**，也不需要 `joy`/`teleop_twist_joy`；
- 手柄和键盘是两套独立的遥控通道，不用按 `teleop_twist_keyboard` 的按键去理解手柄；
- 想确认底盘在动，`ros2 topic echo /odom --once` 看位置变化即可。

配置步骤（只做一次，来自《FishBotV2 上手指南》第 5 章）：

1. **固件 V1.0.5 及以上**（屏幕能显示手柄地址）；Wi-Fi 和蓝牙共用天线，确认天线已接好。
2. 用 **Type-C 数据线**把小车连电脑，打开 <https://fishros.com/#/config-assistant> → 「4 配置」→「扫描配置」。
3. 找到 `ble_addr`，填入**蓝牙遥控器背面的四位数字地址**，点「写入」。
4. 重启 FishBot，打开蓝牙手柄，听到语音播报「**蓝牙已连接**」即连上。
   （手柄会在小车启动后 10 秒内自动连接；没连上就重启小车，或长按车上的 `BOOT` 键重连。）

日常操作：

| 按键 | 作用 |
|---|---|
| 长按蓝牙开关键 | 开 / 关手柄 |
| 单击 `START` | 切换蓝牙控制数据发送/停止（**摇杆无反应先看它**） |
| 单击 `SELECT` | 切换运动学模型：`diff_2wd` / `diff_4wd` / `mecnum` |
| 左摇杆（摇杆 1）前后 | 前进 / 后退（麦轮模式下左右可横移） |
| 右摇杆（摇杆 2）左右 | 原地左转 / 右转 |
| `L1` / `L2` | 线速度 +10% / −10%（默认 0.50 m/s，范围 0~0.50） |
| `R1` / `R2` | 角速度 +10% / −10%（默认 1.00 rad/s，范围 0~3.00） |

> 首次上手先 `L2`/`R2` 把速度降下来，场地留够空间，确认前进、后退、转向方向都正常。

和示教录制的关系：

- `teach_recorder.py` **已经兼容蓝牙手柄**：位姿照常从 `/odom` + TF 读取，**倒车判定不再依赖 `/cmd_vel`**，
  而是依次用「近期 `/cmd_vel` → `/odom` 线速度 → 相邻路径点的位移在车头方向上的投影」兜底，
  所以手柄遥控时 `reverse` 也能正确标出来，**不用为录制特意开 `teleop_twist_keyboard`**。
- 手柄遥控期间，示教终端的单键打标（`r`/`p`/`d`/`s`/`q`）照常可用；
  如果手柄控制数据在发送（`START` 已开），就别同时再起键盘遥控，避免两路指令互相干扰。
- 注意蓝牙遥控距离有限，超出范围或断连后摇杆会没反应，按上面的方式重连（重启小车或长按 `BOOT`）。

---

## 5. 开始示教（录制路线）

另开终端，启动录制：

```bash
python3 demo_teach/teach_recorder.py --pose-source tf
# 可选：--out demo_teach/routes/route_1.json  --dist-step 0.12  --angle-step-deg 10
```

一边用键盘或蓝牙手柄开车，一边在本终端**按单键**打事件点：

| 键 | 事件 | wait_s |
|---|---|---|
| `r` | 红绿灯 `traffic_light` | 10.0 s |
| `p` | 环岛取货 `pickup` | 5.0 s |
| `d` | 送货点 `dropoff` | 3.0 s |
| `s` | 接驳停靠 `shuttle` | 20.0 s |
| `q` / `Ctrl+C` | 保存 JSON 并退出 | — |

- 位移超过 `--dist-step`（默认 0.12 m）或转角超过 `--angle-step-deg`（默认 10°）就记一个点：
  `{"x","y","yaw","reverse","t"}`；`reverse` 的判定顺序是「近期 `/cmd_vel` 线速度（`v < -0.02` 为倒车）→ `/odom` 线速度 → 相邻点位移在车头方向的投影」，
  所以**蓝牙手柄遥控时也能正确标出倒车**（不用另开键盘遥控）。
- 静止超过 2.5 秒后重新起步、且 0.35 m 内没有手动打标 → 自动补一条 `dwell` 事件（按实际停留秒数）。
- 不加 `--out` 会自动递增 `demo_teach/routes/route_1.json` … `route_5.json`（已存在则继续往后排）。

**建议**：录 3~5 条不同路线（`route_1`…`route_5`），每条尽量从同一个起点出发，这样随机抽路线时衔接顺。

退出后检查：

```bash
ls -l demo_teach/routes/
cat demo_teach/routes/route_1.json | head -30
```

---

## 6. 测豆包红绿灯

已内置默认配置（`doubao-seed-2-0-lite-260428` 与方舟视觉 Key），也可显式加载环境变量文件：

```bash
source demo_teach/doubao_config.env
```

用一张本地图片试：

```bash
python3 demo_teach/test_doubao_light.py --image /path/to/light.jpg
```

用实时相机话题试（车对着红绿灯时）：

```bash
python3 demo_teach/test_doubao_light.py --ros-topic /image
```

- 输出应为 `RED` / `GREEN` / `YELLOW` / `UNKNOWN`，并打印耗时和 HSV 对照。
- 也可 `--light-mode hsv` 只跑本地颜色识别（不联网、秒出）。
- 没有 key 或网络不通时返回 `UNKNOWN`（不会误报成绿灯），日志里能看到原因。

---

## 7. 自动演示（闭环回放）

停掉键盘遥控并确认手柄控制数据已停止发送（`START` 再按一次；蓝牙手柄直连底盘固件、不走 `/cmd_vel`，但回放时也让它别动），用 `ros2 topic info /cmd_vel -v` 确认 `/cmd_vel` 只有回放一个发布者，然后：

```bash
python3 demo_teach/teach_player.py \
  --routes-dir demo_teach/routes \
  --pose-source tf \
  --light-mode doubao \
  --light-timeout 15 \
  --cycle-wait 15 \
  --cycles 0
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--routes-dir` | `demo_teach/routes` | 路线目录 |
| `--pose-source tf\|odom` | `tf` | 位姿来源 |
| `--light-mode doubao\|hsv\|mock` | `doubao` | 红绿灯识别方式；`mock` 直接放行 |
| `--light-timeout` | 37.0 | 红绿灯最长等待（秒），超时后打印「判断为绿灯，自动放行」并继续行驶 |
| `--cycle-wait` | 15.0 | 一圈结束后的停车等待（秒） |
| `--max-speed` | 0.22 | 前进最大速度 |
| `--reverse-speed` | 0.12 | 倒车最大速度 |
| `--parallel-speed` | 0.18 | `parallel_start` 并行区巡航速度 |
| `--overtake-speed` | 0.28 | `overtake_start` 超车区速度 |
| `--lookahead` | 0.22 | 前视距离；路径进度只跟随实际车辆位置 |
| `--fixed-dock` / `--no-fixed-dock` | 开 | 所有路线结尾统一执行已验证的固化倒车入库停到底 |
| `--resume-nearest` | 关 | 从当前位置最近的路线点继续演示（半途续跑用） |
| `--use-scan` / `--no-scan` | 开 | 前进时检查未来 0.26 m 行驶弧线足迹（倒车时自动关闭免误触后墙） |
| `--cycles` | 0 | 跑几圈；0 = 无限循环 |
| `--announce` | 关 | 小车扬声器播报（豆包 `zh_female_vv_jupiter_bigtts` 音色） |
| `--audio-dir` | `demo_teach/audio` | 16kHz 单声道 PCM16 WAV 播报文件 |
| `--collision-radius` | 0.13 | 足迹半径：配置的底盘半径 0.10 m 加 0.03 m 余量 |
| `--laser-x` | 0.10 | 雷达相对底盘中心的前向偏移，与静态 TF 一致 |
| `--align-start` | 关 | 起步前原地对准下一段示教方向 |
| `--peer-id` | 无 | 同网对车 `robot_id`（如 `robot2`），配合 `sync_wait` 同步发车 |

行为要点：

- **洗牌牌堆**：随机抽路线，一轮内不重复；抽完一轮重新洗牌。
- **分段跟踪**：按点的 `reverse` 标志分段，Pure Pursuit + 航向纠偏闭环；每段到终点后进下一段，
  全部走完再原地对准终点 `yaw`，然后刹停。
- **事件点**：`pickup`/`dropoff`/`shuttle`/`dwell` 刹停等 `wait_s` 秒；`traffic_light` 刹停后
  按 `--light-mode` 识别，豆包每次响应后间隔 2 s 再询问，直到 `GREEN`；超时保持停车。
- **一圈结束**：停车等 `--cycle-wait`（15 s）后抽下一条路线。

### 单次巡航与红绿灯播报

当前 `route_1.json` 仅有两处红绿灯，不含取送货、接驳事件。原始文件保存在
`backups/20261223_145625/route_1.json`，优化后保留真实倒车入位。

确认底盘、定位、相机和 `audio_driver` 已运行，手柄停止发送，车辆在录制起点：

```bash
source demo_teach/doubao_config.env
/usr/bin/python3 demo_teach/teach_player.py \
  --pose-source tf --light-mode doubao --light-timeout 60 \
  --max-speed 0.14 --reverse-speed 0.08 --cycles 1 --announce
```

播报包括巡航、等待红绿灯、绿灯放行、障碍等待、倒车入位及结束。
弯道遇近障碍时，先检查原地转向足迹，再沿示教下一段方向低速旋转，
对准后重新检查前进弧线。段尾的检测范围在本段停车位置截止；障碍消失后连续确认 0.8 秒再起步。
每个控制周期只发布一次转向指令，避免零速交替制动。
如果路线前方仍被车辆等障碍占用，就保持等待；没有任意选方向绕行的功能。
如需保存实车运行轨迹及超时/偏离保护，可将上述脚本替换为 `run_demo_once.py`；
它固定执行一遍，日志写入 `review/run_*.json`，默认十分钟内未完成就停车。
固定播报采用本机 libespeak-ng 普通话合成，不调用豆包对话模型；需要重建 WAV 时运行
`/usr/bin/python3 demo_teach/build_demo_audio.py`。豆包视觉通过现场摄像头识别灯色。
实时语音桥接独立运行，`--mute-mic` 表示不上传麦克风，只验证会话连接。
当前语音 Key 可以建立 Seeduplex 会话，但单独 TTS 接口返回资源未授权。

> **安全第一**：第一次真跑建议先把 `--max-speed` 调到 0.10 左右、`--no-scan` 关掉再用
> （默认开 `/scan` 障碍刹停），并在场地旁边留人随时按 `Ctrl+C`。
> `Ctrl+C` 会停车退出。

---

## 8. 实时语音交流（Seeduplex 3.0）

`demo_teach/doubao_voice_bridge.py` 是 Seeduplex 3.0 实时全双工语音桥接 ROS 2 节点：
把 `fishbot_driver` 的 `audio/mic` 送上豆包，再把豆包返回的语音播到 `audio/spk`。

```text
audio/mic ──▶ 重采样 16 kHz ──▶ input_audio_buffer.append ──▶ 豆包 Seeduplex
audio/spk ◀── 重采样 16 kHz + 1024 字节分片 ◀── response.output_audio.delta
```

### 8.1 前置：音频驱动 + 安装 websockets

先起音频驱动（`audio_driver` 发布 `audio/mic`、订阅 `audio/spk`）。`base_laser.launch.py` 只起底盘+雷达、**不含音频**，
要另开一个终端跑音频节点（或在还没起底盘时直接用一条命令起「底盘+相机+音频」）：

```bash
# 方式 A：底盘已经用 base_laser.launch.py 起好了，只补音频节点
ros2 run fishbot_driver audio_driver --ros-args -p device_ip:=192.168.4.1

# 方式 B（二选一，别和 base_laser.launch.py 同时起）：一条命令起 底盘 + 相机 + 音频
ros2 launch fishbot_driver fishbot_driver.launch.py

# 验证音频话题存在（约 50 Hz，每帧 20 ms，16 kHz 单声道 S16_LE）：
ros2 topic list | grep audio
ros2 topic hz audio/mic
```

安装 WebSocket 依赖（没有 `websockets` 时脚本启动会提示这一步）：

```bash
pip3 install websockets
```

### 8.2 启动桥接

```bash
cd ~/DriveLab-roscar
source /opt/ros/humble/setup.bash
source install/setup.bash            # 需要 fishbot_msgs/msg/AudioFrame

# 1) 正式对话：对着麦克风说话，小车通过喇叭回答
python3 demo_teach/doubao_voice_bridge.py

# 2) 无麦测试：启动后发一条文本问候，检查播报链路是否通
python3 demo_teach/doubao_voice_bridge.py --text "你好"

# 3) 只测播报/文本，不上行麦克风
python3 demo_teach/doubao_voice_bridge.py --mute-mic --text "你好"
```

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `--mic-topic` | `audio/mic` | 麦克风话题 |
| `--spk-topic` | `audio/spk` | 喇叭话题 |
| `--mute-mic` | 关 | 不上行麦克风，只测试播报/文本 |
| `--text "你好"` | 无 | 启动后发一条文本问候（`conversation.item.create` + `response.create`），无麦测试用 |
| `--loopback-guard` | 关 | 播报中只放行能量较大的麦克风帧，降低自激串话（喇叭外放、没做回声消除时推荐） |
| `--speaker` | `zh_female_vv_jupiter_bigtts` | 音色，覆盖 `DOUBAO_VOICE_SPEAKER` |
| `--proto-ver` | `1.2.6.1` | 协议版本，覆盖 `DOUBAO_VOICE_PROTO_VER` |
| `--url` | 见下 | 覆盖 `DOUBAO_VOICE_URL` |
| `--verbose` | 关 | 打印所有服务端事件类型，排查协议改名用 |

环境变量与默认值（**两把密钥不可混用**）：

| 变量 | 默认 | 说明 |
|---|---|---|
| `DOUBAO_VOICE_URL` | `wss://openspeech.bytedance.com/api/v3/duplex/realtime/dialogue` | WebSocket 地址 |
| `DOUBAO_VOICE_API_KEY` | `YOUR_DOUBAO_VOICE_API_KEY` | **语音专用 Key**，放在 `X-Api-Key` 请求头；脚本**只读这个变量**，绝不回退 `OPENAI_API_KEY` / `ARK_API_KEY` |
| `DOUBAO_VOICE_SPEAKER` | `zh_female_vv_jupiter_bigtts` | 播报音色 |
| `DOUBAO_VOICE_PROTO_VER` | `1.2.6.1` | 放到 `session.model` |

或者直接加载配置文件（里面同时有视觉 Key 和语音 Key）：

```bash
source demo_teach/doubao_config.env
```

> **两把密钥不可混用！**
> - 红绿灯识别（`doubao_vision.py`）用 `OPENAI_API_KEY` / `ARK_API_KEY`（火山方舟视觉，`ark-` 开头），走 `https://ark.cn-beijing.volces.com`；
> - 实时语音（`doubao_voice_bridge.py`）用 `DOUBAO_VOICE_API_KEY`（`92adb8c8-...`），走 `wss://openspeech.bytedance.com`，请求头是 `X-Api-Key`；
> - 把方舟 Key 填进语音桥接，或把语音 Key 回退给视觉，都会鉴权失败。桥接脚本已刻意**不回退**读 `OPENAI_API_KEY` / `ARK_API_KEY`。

### 8.3 行为与排查

- **连接后立即 `session.create`**：带上 `session.model`、`voice`、`input_audio_format="pcm16"`、
  `output_audio_format="pcm16"`、`input_audio_sample_rate=16000`、`output_audio_sample_rate=24000`、`instructions` 人设。
- **上行**：`audio/mic` 每帧若采样率不是 16 kHz，会用 `audioop.ratecv` 重采样到 16 kHz，
  按 20 ms（640 字节）分帧发 `input_audio_buffer.append`。
- **下行**：`response.audio.delta` / `response.output_audio.delta` 的 base64 音频按 24 kHz 解码，
  重采样到 16 kHz 后按每片 1024 字节（约 32 ms）发布到 `audio/spk`。
- 文本事件（`conversation.item.input_audio_transcription.*`、`response.*audio_transcript.*`）会打印用户转写和 AI 回复；
  `input_audio_buffer.speech_started` 会清空待播缓冲、立即停掉后续播报，实现打断（已经发到 `audio/spk` 的少量分片无法回收）；`error` 事件会打印完整 JSON。
- 断线会自动重连（1 s 起、最长 10 s 退避）；`Ctrl+C` 退出。

| 现象 | 处理 |
|---|---|
| 启动报 `[依赖缺失] ... websockets` | `pip3 install websockets` |
| 启动报 `导入 rclpy 失败` / `fishbot_msgs` | 先 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash` |
| 连不上 / 401 / 鉴权失败 | 检查 `DOUBAO_VOICE_API_KEY` 是否用了语音 Key；看日志里的 `服务端报错` JSON |
| 没声音 | 确认 `audio_driver` 在跑、`ros2 topic hz audio/spk` 有数据；先用 `--text "你好"` 验证 |
| 对话串话、自己和自己聊 | 加 `--loopback-guard`，或先用 `--mute-mic` 验证播报链路 |
| 播报有杂音/速度不对 | 确认 `output_audio_sample_rate` 是 24000；看 `error` 事件是否提示格式不对 |

---

## 9. 故障速查

| 现象 | 处理 |
|---|---|
| 录制启动后一直「等待位姿」 | 导航没起 / 初始位姿没给；`ros2 run tf2_ros tf2_echo map base_link` 应持续输出 |
| 按 `r`/`p` 没反应 | 录制终端不是前台焦点，或 stdin 不是 tty；重开终端，确认是终端窗口 |
| 回放车不动 | 确认 `/cmd_vel` 只有回放一个发布者；`--pose-source odom` 时确认 `/odom` 有数据 |
| 一启动就刹停 | 检查定位和雷达是否更新，以及行驶方向 0.26 m 内是否有障碍；不要关闭检测来绕过故障 |
| 豆包一直 `UNKNOWN` | 看日志：缺 key、HTTP 错误还是超时；先用 `test_doubao_light.py --image` 排除图片问题 |
| 红绿灯处不放行 | 只有识别到绿灯才放行；超时保持停车并结束，检查实际灯色、相机视野及视觉接口 |
| 抽路线重复感强 | 正常：牌堆一轮内不重复；路线数太少就多录几条 |
| 手柄摇杆没反应 | 确认手柄已播报「蓝牙已连接」；单击 `START` 打开控制数据发送；超出蓝牙距离就重连 |
| 手柄遥控时录制 `reverse` 不准 | 确认 `teach_recorder.py` 用 `/odom` 有数据；它已用位移投影兜底，不需要 `/cmd_vel` 遥控 |
| 语音桥接报缺 `websockets` | `pip3 install websockets`（Ubuntu 22.04 自带的 Python 3.10 仍带 `audioop`，重采样无需额外安装） |

---

## 10. 目录结构

```text
demo_teach/
├── doubao_vision.py
├── doubao_config.env        # 视觉 Key + 语音 Key 配置（两把密钥不可混用）
├── doubao_voice_bridge.py   # Seeduplex 3.0 实时全双工语音桥接
├── build_demo_audio.py      # 豆包音色（zh_female_vv_jupiter_bigtts）播报 WAV 生成器
├── teach_recorder.py        # 示教录制（支持 r/p/d/s 及 w/g/o/n 双车标定）
├── teach_player.py          # 示教闭环回放（固化入库/37s绿灯/避障绕行/豆包播报）
├── web_dashboard.py         # 展览大屏监控与遥控前端（http://127.0.0.1:8080）
├── run_demo_once.py         # 单圈演示包装器（带偏离/超时保护与报告）
├── test_doubao_light.py
├── test_teach_player.py     # 13 项控制器单元测试
├── README.md
├── audio/                   # 13 条豆包音色播报 WAV（16 kHz 单声道 PCM16）
├── backups/                 # 原始与校验后的路线备份
└── routes/                  # 正式路线 route_1.json ~ route_3.json
```

---

## 11. 展览现场接手速查（最新改动与完整启动顺序）

### 11.1 已固化的系统改动汇总

1. **底盘雷达尾部遮挡滤波**（`src/fishbot_driver/fishbot_driver/base_driver.py`）：
   默认开启 `scan_mask_enabled=True`，过滤 `laser_link` `[46.0°, 122.0°]` 且 `r <= 0.32 m` 的车尾加装屏幕遮挡点。
2. **纯挡板 SLAM 地图与高精度 AMCL**（`src/fishbot_nav2/`）：
   - 默认地图已切换为无地面标线干扰的 `maps/slam_clean_map.yaml`（`0.03 m/px`）；
   - `params/fishbot_nav2.yaml` 已收紧 AMCL（`update_min_d=0.05`、`update_min_a=0.05`、`sigma_hit=0.06`、`z_hit=0.85`、`max_beams=180`）；
   - `launch/lane_map_navigation.launch.py` 已写入固定充电位默认初始位姿：`initial_x:=-1.762`、`initial_y:=-2.474`、`initial_yaw:=-2.247`。
3. **Wayland 桌面防闪屏与防点击偏移**（`setup_env.sh`）：
   检测到 `XDG_SESSION_TYPE=wayland` 时自动设置 `QT_QPA_PLATFORM=xcb`。
4. **多车/大屏位姿广播修复**（`src/fishbot_multi/fishbot_multi/pose_broadcaster.py`）：
   `/amcl_pose` 改为 `TRANSIENT_LOCAL` QoS，并增加 `use_tf_fallback=True`（停车期间改读 TF `map->base_link` 持续 10 Hz 广播到 `/peers/poses`）。
5. **示教回放与语音升级**（`demo_teach/teach_player.py` & `build_demo_audio.py`）：
   - 全部 13 条播报（含 `pickup` 取货、`dropoff` 送货、`shuttle` 接驳、`charging` 无线充电）已用豆包音色 `zh_female_vv_jupiter_bigtts` 合成；
   - 红绿灯最长等待 `37.0 s`，超时后日志输出 `[红绿灯] 判断为绿灯，自动放行` 并继续行驶；
   - 遇障停等 `1.5 s` 后自动扫描左右无障碍通道并原地转向绕行；
   - 倒车段自动跳过 `/scan` 刹停，并通过 `--fixed-dock` 统一退回充电位 `(-1.749, -2.4645)` 后播报无线充电。
6. **大屏前端监控与控制**（`demo_teach/web_dashboard.py`）：
   提供实时地图位置/轨迹、电量/速度/任务状态、`/rosout` 日志、以及前进/后退/左转/右转/急停/暂停/继续/停止按钮。

### 11.2 接手后标准启动顺序（每个终端先执行前置环境）

> **所有终端统一前置**（务必退出 conda `base` 的 Python 3.13，统一使用 `ROS_DOMAIN_ID=42`）：
> ```bash
> conda deactivate 2>/dev/null || true
> export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
> cd /home/lzt/project/DriveLab-roscar && source setup_env.sh
> ```

1. **终端 1：底盘 + 雷达 + 相机 + 音频（一键全起，或分别起）**
   ```bash
   ros2 launch fishbot_driver fishbot_driver.launch.py
   ```
   > 若分开起：`base_laser.launch.py`、`camera_only.launch.py`、`ros2 run fishbot_driver audio_driver --ros-args -p device_ip:=192.168.4.1`。
2. **终端 2：AMCL 定位与导航**（车摆在固定充电位时自动带入默认初始位姿，免点 RViz）
   ```bash
   ros2 launch fishbot_nav2 lane_map_navigation.launch.py rviz:=true
   ```
3. **终端 3：位姿广播（大屏 & 同网双车同步）**
   ```bash
   ros2 run fishbot_multi pose_broadcaster --ros-args -p robot_id:=robot1 -p stale_timeout:=60.0
   ```
4. **终端 4：大屏监控前端**（浏览器打开 `http://127.0.0.1:8080` 或 `http://<本机IP>:8080`）
   ```bash
   /usr/bin/python3 demo_teach/web_dashboard.py --port 8080
   ```
5. **终端 5：启动自动演示（确认蓝牙手柄 `START` 已关闭）**
   ```bash
   source demo_teach/doubao_config.env
   /usr/bin/python3 demo_teach/teach_player.py \
     --pose-source tf --light-mode doubao --announce --cycle-wait 15 --cycles 0
   ```
   > 若要继续补录 `route_4` / `route_5`：先停掉 `teach_player.py`，开手柄 `START`，运行 `/usr/bin/python3 demo_teach/teach_recorder.py --pose-source tf`；如果从半途接着跑，加 `--resume-nearest`。
   > 控制器单元测试：`(cd demo_teach && /usr/bin/python3 -m unittest test_teach_player.py)`。
