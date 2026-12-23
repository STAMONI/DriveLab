# DriveCore · 逸夫楼多机协同展示平台 (`exhibition_web`)

面向科技展与教学演示的轻量级多机协同展示网站（Studio Light 工业风），支持 **ROS 车（FishBot V2）**、**RC 车（Bronco C63A · VoxGuard）** 与 **双足机械鸭（Microduck R17）** 的实时定位、指令调度、3D 数字孪生联动与状态监测。

## 目录结构

```text
sim_edu_platform/
├── index.html                  # 主展示前端（展示台 / 机械鸭展示 / 监测站 / 技术文档）
├── server.py                   # Python 标准库后端服务（默认端口 :8099）
├── start_exhibition.sh         # 科技展一键启动 / 健康自检 / 3D 相机重启脚本
├── real_cars/                  # 三机双向桥接与标定
│   ├── ros_car_reporter.py     # ROS 2 (FishBot V2 + Nav2) 位姿上报与指令执行节点
│   ├── rc_car_reporter.py      # RC 车本地 UDP 转发辅助脚本
│   ├── duck_bridge.py          # Microduck-Console-Studio-V260 (R17) HTTP+WS 协议桥接
│   ├── duck_bot_reporter.py    # 机械鸭位姿上报辅助脚本
│   └── calibration.json        # 三机在线坐标对齐偏移持久化文件
├── duck_studio/                # 机械鸭 3D 数字孪生与编排演示模块（离线 Three.js）
│   ├── embed.js                # 3D 展示台控制逻辑、5 套编排流程与 R17 虚拟手柄
│   ├── duck.js / pose.js ...   # 15 路关节实时渲染模块
│   ├── assets/duck-visual.bin  # 官方机械鸭 3D 视觉模型
│   └── vendor/                 # 离线 Three.js 与 OrbitControls
└── yifu_map/                   # 逸夫楼 7.5m×4.0m 15× 双 U 环路数字孪生地图与 3D 同步
    ├── build_yifu_map.py       # OpenDRIVE 路网与语义区生成器
    ├── carla_fleet_sync.py     # 三机 3D 同步 + 高空俯视相机（:18085）+ AR 区域叠层
    └── switch_map.sh           # 一键加载逸夫楼地图
```

## 快速启动

### 1. 本地独立离线运行（无需服务器、无需 Docker/CARLA）

在任意 **Windows / Mac / Linux** 电脑上（只需 Python 3，零第三方依赖）：

```bash
cd sim_edu_platform
python3 server.py --port 8099 --demo
```

打开浏览器访问 `http://127.0.0.1:8099` 即可直接体验以下全部功能（后端内置 `yifu_map/yifu_map_cache.json` 离线兜底）：
- **展示台**：完整逸夫楼 2D 高精地图 + 三台实车实时定位/指令控制/模拟演示 + 在线坐标对齐；
- **机械鸭展示**（`/duck`）：3D 机械鸭数字孪生、5 套编排演示流程、单个动作/表情、按键遥控与 R17 双摇杆手柄、豆包 AI 语音；
- **监测站**（`/monitor`）：ROS 车、RC 车、机械鸭三机实时运行参数与指令执行反馈表；
- **技术文档**（`/docs`）：自动驾驶全栈技术链路、各模块原理与多机接入协议说明。

### 2. 查看 CARLA 三维俯视实景（需连接到仿真服务器）

> **说明**：右上角「三维实景」中的 **CARLA 1.0 高空俯视画面** 依赖显卡服务器上的 CARLA 仿真引擎与 `:18085` 俯视相机流，本地笔记本独立运行时不会显示 CARLA 3D 画面（但点击右上角 **`鸭子视角`** 仍可在局域网直连机械鸭头部 WebRTC 摄像头）。

如需查看完整的 **CARLA 3D 俯视实景**：
- **方式 A（局域网直连服务器，推荐）**：在服务器上启动完整展厅服务后，浏览器直接访问 `http://<服务器IP>:8099`；
- **方式 B（跨网段 / 校外通过 SSH 端口转发）**：
  ```bash
  ssh -N -L 8099:127.0.0.1:8099 <用户名>@<服务器IP>
  ```
  然后本地浏览器访问 `http://127.0.0.1:8099`。
- **服务器端一键启动命令**：
  ```bash
  bash start_exhibition.sh --demo      # 一键拉起全部服务（含 CARLA 1.0 + 3D 相机 + 演示模式）
  bash start_exhibition.sh status      # 查看所有服务健康状态
  bash start_exhibition.sh restart-cam # 仅秒级重启 3D 俯视相机 (:18085)
  ```

## 三台实车接入方法

1. **ROS 车（FishBot V2 · ROS 2 Humble + Nav2）**
   - **方式 A（推荐，HTTP 直连 `demo_teach/web_dashboard.py`）**：车端运行 `python3 demo_teach/web_dashboard.py --port 8080`，在「展示台 → 实车连接 ▾」第一行填入 `http://<ROS车IP>:8080` 点「连接」，自动同步 `/api/state` 位姿/电量并转发 `/api/task` 与 `/api/cmd_vel` 急停。
   - **方式 B（ROS 2 节点上报）**：
     ```bash
     python3 real_cars/ros_car_reporter.py --server http://<主机IP>:8099 --map-1222
     ```
     订阅 `/amcl_pose`（`RELIABLE + TRANSIENT_LOCAL` QoS + TF 兜底）、`/odom`、`/battery`，接收网页导航/急停指令并回传实时反馈。

2. **RC 车（Jetson Bronco C63A · VoxGuard `:8080`）**
   - 在「展示台 → 实车连接 ▾」填入车端地址（如 `http://192.168.50.2:8080`）点击「连接」；
   - 后端自动 5 Hz 轻量轮询 `/api/fast_pose`、1 Hz 同步 `/api/nav/status`（循迹圈数、CSI 红绿灯实时识别与离线语音播报文本），控制指令对接 `/api/route/loop`（带 `motion_confirmed` 安全确认）、`/api/control`（含按住遥控）、`/api/nav/cancel`、`/api/nav/relocalize`、`/api/voice/test` 与 `/api/estop`；
   - 点击右上角 **`RC视角`** 可直接拉取车端 `/api/camera/stream` 前视画面（含红绿灯/车道线叠层）。

3. **机械鸭（Microduck R17 · `Microduck-Console-Studio-V260`）**
   - 在本机（或通过 SSH `-R 8091:127.0.0.1:8091` 转发）启动鸭子中控：
     ```bash
     python3 console.py --ssh radxa@<机械鸭IP> --feetech --port 8091
     ```
   - 在「展示台 → 实车连接 ▾」或「机械鸭展示」右上角填入 `http://127.0.0.1:8091` 点击「连接实机」。
   - 上电后依次点击 **「回 HOME」→「进入保持」** 即可执行编排流程、虚拟手柄与豆包 AI 语音。
