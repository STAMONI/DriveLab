# FishBot V2 ROS 2 上手指南

> 面向零基础学弟学妹的项目入门教程：从开箱、联网、遥控，到建图、导航、自动回充和 AI 语音视觉。
>
> 适用环境：**Ubuntu 22.04 + ROS 2 Humble**
>
> 整理自 FishBot V2 项目配套资料，供实验室内部教学使用。
>
> 说明：教程中的命令、参数和话题名均保留原始写法，可直接复制执行；章节顺序按学习路径重新编排。

---

## 目录

| 章节 | 内容 | 你将完成 |
| --- | --- | --- |
| [第 0 章](#ch0) | 写在前面 | 了解学习路线与操作约定 |
| [第 1 章](#ch1) | 认识 FishBot V2 | 看懂硬件、OLED 状态与按键，必要时烧录固件 |
| [第 2 章](#ch2) | 环境搭建 | 装好 Ubuntu + ROS 2，编译工作空间 |
| [第 3 章](#ch3) | 连接机器人 | 掌握 AP / STA / UART 三种通信方式 |
| [第 4 章](#ch4) | 让机器人动起来 | 启动底盘雷达、键盘遥控、查看里程计与 RViz |
| [第 5 章](#ch5) | 蓝牙手柄遥控 | 配置手柄，脱离电脑键盘控制 |
| [第 6 章](#ch6) | 激光雷达建图 | 用 SLAM 建立一张可导航的二维地图 |
| [第 7 章](#ch7) | Nav2 自主导航 | 在地图上定位并自主规划路径 |
| [第 8 章](#ch8) | 自动回充 | 让机器人自己找到充电桩并倒车充电 |
| [第 9 章](#ch9) | AI 大模型准备 | 开通阿里云百炼并拿到 API Key |
| [第 10 章](#ch10) | AI 语音对话 | 唤醒机器人并进行自然语言对话 |
| [第 11 章](#ch11) | AI 视觉识别 | 让机器人“看懂”摄像头画面 |
| [第 12 章](#ch12) | 功能拓展 | 外接笔记本/开发板与 USB 相机 |
| [附录 A](#附录-a-常见问题) | 常见问题 | 快速定位环境、串口、网络、定位问题 |
| [附录 B](#附录-b-命令速查) | 命令速查 | 按功能查命令 |
| [附录 C](#附录-c-术语表) | 术语表 | 看懂 ROS 2 与机器人术语 |

---

<a id="ch0"></a>

## 第 0 章 写在前面

### 0.1 这份教程适合谁

这份教程面向**第一次接触 ROS 2 和移动机器人**的同学。你不需要提前学过 ROS 2，也不需要会写复杂的 C++ 或 Python；只要会用 Linux 终端、能照着命令执行，就可以从第一页做到最后一页。

如果你已经有一点编程基础，可以更快上手；如果完全没有，也不用担心——教程里每一个功能都按照“**先跑起来，再理解原理**”的顺序组织。先看到机器人动、地图建出来、语音能对话，再去追问背后的算法，学习会轻松很多。

### 0.2 学完你能做什么

完成这套教程后，你将能够独立完成下面这些事情：

- 在 Ubuntu 22.04 上安装并配置 ROS 2 Humble 工作空间；
- 通过 AP、STA 或 UART 三种方式把电脑和 FishBot V2 连接起来；
- 用键盘或蓝牙手柄遥控机器人，并读懂里程计 `/odom` 数据；
- 用激光雷达完成 SLAM 建图，保存地图并用于后续导航；
- 用 Nav2 设置初始位姿和目标点，让机器人自主规划路径；
- 完成自动回充的场地布置、桩前点标定和回充测试；
- 接入阿里云百炼大模型，实现语音唤醒、语音对话和视觉问答；
- 把 FishBot V2 接到笔记本、树莓派等外接算力设备上，继续做自己的扩展。

### 0.3 建议的学习路线

整套内容按“先连接、再运动、再建图导航、最后加 AI”的顺序编排。建议不要跳章，尤其是第 2～4 章，它们是后面所有功能的基础。

| 阶段 | 章节 | 目标 |
| --- | --- | --- |
| 第一阶段：认识与准备 | 第 1～3 章 | 认识硬件，装好环境，成功连上机器人 |
| 第二阶段：运动与建图 | 第 4～6 章 | 能遥控，能看里程计，能建出地图 |
| 第三阶段：导航与回充 | 第 7～8 章 | 能自主导航，能自动回充 |
| 第四阶段：AI 能力 | 第 9～11 章 | 能语音对话，能视觉识别 |
| 第五阶段：拓展 | [第 12 章](#ch12) | 能外接算力板和相机做二次开发 |

其中**第 5 章（蓝牙手柄）**和**第 12 章（功能拓展）**可以根据手头设备选做；其余章节建议完整走一遍。

### 0.4 阅读与操作约定

为了避免“命令明明一样，为什么我这里报错”，请先记住下面几条约定：

1. **命令块可以直接复制。** 教程中的命令不需要在开头额外输入 `$`，整段复制到终端执行即可。
2. **每打开一个新终端，都要先加载环境。** 具体命令见 [2.5 节](#25-每个新终端都要-source)。忘记 `source` 是新手最常见的报错原因。
3. **教程默认使用 AP 模式。** 此时机器人 IP 固定为 `192.168.4.1`。如果你用的是 STA 模式，请把命令中的 IP 换成机器人屏幕显示的实际 IP。
4. **命令中的占位符要按实际情况替换。** 例如 `/你的项目地址/fishbot_v2_slam_ros2`、`/dev/ttyUSB0`、`你的 API Key`。除这些占位符外，其余命令保持原样。
5. **一个功能只启动一次。** 重复执行 `ros2 launch` 会导致节点重名、串口被占用等问题。切换功能前，先在对应终端按 `Ctrl + C` 停止旧节点。
6. **遇到报错先看附录 A。** 大部分环境问题、串口问题和网络问题都已经收录在常见问题里。

### 0.5 开始前需要准备什么

**硬件：**

- FishBot V2 机器人一套（含底盘、激光雷达、摄像头、麦克风/扬声器、OLED、充电桩）；
- 一根**支持数据传输**的 Type-C 线（只能充电的线无法烧录和配置）；
- 配套 USB 无线网卡（台式机必用；笔记本用它连机器人热点，自带 Wi-Fi 保留上网）；
- 一台安装 Ubuntu 22.04 的电脑（实体机最稳，虚拟机也可以，但需要配置 USB 设备直通）；
- 可选：蓝牙手柄、弹簧对桩板、外接 USB 摄像头。

**软件与账号：**

- Ubuntu 22.04；
- ROS 2 Humble；
- 阿里云百炼账号（第 9 章使用，可先申请免费额度）。

准备好了就可以开始。建议先把机器人放在桌面上，接好电源，但**先不要急着让它跑**——下一章我们先认识它。

---

<a id="ch1"></a>

## 第 1 章 认识 FishBot V2

### 1.1 一台 FishBot V2 由什么组成

FishBot V2 是一台以 ROS 2 为软件框架的移动机器人。它支持**二驱差速、四驱差速和四驱麦克纳姆轮**三种底盘，出厂时已经根据车体配置好对应的运动学模型。

先认识一下车上的主要部件，后面看到相关名词就不会陌生：

| 部件 | 作用 |
| --- | --- |
| 底盘、电机与编码器 | 执行前进、后退、转向；编码器记录轮子转动，用于计算里程计 |
| 核心板（主控） | 运行底盘固件，负责电机控制、雷达数据、音频、网络通信 |
| 激光雷达 | 扫描周围环境，用于建图、导航定位和自动回充找桩 |
| 摄像头 / 视觉模组 | 采集图像，供 AI 视觉识别使用 |
| 麦克风与扬声器 | 采集语音、播放语音回答 |
| OLED 显示屏 | 显示当前通信模式、连接状态、运动学模型、串口波特率 |
| Type-C 接口 | 烧录固件、修改配置、UART 有线通信、给充电桩供电 |
| 充电桩与弹簧对桩板 | 自动回充时与机器人车尾接触充电 |
| 蓝牙手柄（选配） | 不依赖电脑键盘的遥控方式 |
| USB 无线网卡（配套） | 让电脑连接机器人热点，同时保留原本的外网连接 |

### 1.2 第一次开机：先看 OLED

打开机器人电源后，先不要动它，观察 OLED 屏幕。屏幕上最重要的几类信息如下：

| 显示内容 | 含义 |
| --- | --- |
| `wifi:ap` | 当前为 AP 模式，机器人自己创建 Wi-Fi 热点 |
| `wifi:sta` | 当前为 STA 模式，机器人连接现场已有 Wi-Fi |
| `wifi:off` | 无线关闭，使用 UART 串口有线通信 |
| `stat=connected` | 上位机（你的电脑）已经和机器人连接成功 |
| `stat=waiting` | 正在等待上位机连接；有线模式下只插线不启动程序时也会显示 waiting |
| `baud=115200` | 当前串口波特率为 115200 |
| `diff_2wd` / `diff_4wd` / `mecnum` | 当前运动学模型：二驱差速 / 四驱差速 / 麦克纳姆轮 |

刚上电时看到 `stat=waiting` 是正常的，说明机器人已经启动、正在等待电脑连接。等你在电脑上启动驱动后，它才会变成 `stat=connected`。

> **小提示：** 如果屏幕显示的模式和你预期的不一样，先别急着改代码，按下一节的按键说明切换模式即可。

### 1.3 OLED 与按键操作

FishBot V2 的核心板上没有一堆复杂的按钮，常用操作都集中在几个按键上：

| 操作 | 作用 |
| --- | --- |
| 连续按两次 `ROOT` | 切换通信模式（AP / STA / UART，具体顺序以屏幕显示为准） |
| 单击 `BOOT` | 切换运动学模型：`diff_2wd` → `diff_4wd` → `mecnum` |
| 双击 `BOOT` | 切换到 `wifi:off`，即 UART 有线通信模式 |
| 长按 `BOOT` | 蓝牙手柄断开后，用于重新连接 |
| 按一次 `RST` | 重启核心板 |

> **注意：** 不同固件版本的按键定义可能略有差异。操作前先看清 OLED 当前显示，再按按键；如果按一次没有反应，不要连续乱按，等屏幕刷新后再判断。

### 1.4 固件烧录（需要更新时再做）

FishBot V2 **出厂前已经烧录好固件**，拿到手可以直接开机使用。只有下面两种情况需要自己烧录：

1. 官方发布了新固件，需要升级；
2. 你要使用**蓝牙手柄**，需要 **V1.0.5 及之后**的固件。

烧录步骤：

1. 准备一根**支持数据传输**的 Type-C 线，将机器人 Type-C 口与电脑连接；
2. 打开烧录助手：<https://fishros.com/#/config-assistant>；
3. 输入开发板上的二维码编号（例如 `37260050`），识别设备信息；
4. 按页面提示完成烧录；
5. **烧录完成后必须重启设备**，新固件才会生效。

![输入二维码编号识别设备](images/firmware-001.jpg)

![烧录助手识别到的设备信息](images/firmware-002.jpg)

![按页面提示进行烧录](images/firmware-003.jpg)

![烧录过程](images/firmware-004.jpg)

![烧录完成](images/firmware-005.jpg)

> **注意：** 如果电脑完全识别不到设备，优先换一根**确认能传数据**的 Type-C 线；很多“只能充电”的线会导致烧录助手找不到设备。

---

<a id="ch2"></a>

## 第 2 章 环境搭建

### 2.1 安装 Ubuntu 22.04 与 ROS 2 Humble

开始之前，请先准备好 Ubuntu 和 ROS 2 环境。推荐使用：

**Ubuntu 22.04 + ROS 2 Humble**

相比虚拟机，实体机运行机器人相关程序更加稳定，因此更推荐直接安装 Ubuntu 实体机。如果还没有安装，可以参考下面的教程：

- 视频教程：《ROS2 开发环境搭建之安装虚拟机和 Ubuntu》（已安装实体机 Ubuntu 的可跳过）
- 视频教程：《在 Ubuntu 中安装 ROS2》
- 文字教程：《一键安装 ROS》

这里也准备了 Ubuntu 22.04 的镜像 ISO 文件，可按需自取：

> 百度网盘：链接 <https://pan.baidu.com/s/1RdaWFDfkoqzoiUN1GHT4bA?pwd=pstf> 提取码：`pstf`

安装 ROS 2 可以使用一键安装工具。打开一个新的终端，输入：

```bash
wget http://fishros.com/install -O fishros && . fishros
```

> **注：** ROS 安装耗时约 15 分钟，耐心等待安装完成后再继续。

如果 Ubuntu 22.04 出现串口无法识别或权限不足的问题，可以参考：

- 占用问题：<https://fishros.org.cn/forum/topic/1050/ubuntu22-04-ch340系列串口芯片无法识别终极问题解决方案>
- 权限问题：<https://fishros.org.cn/forum/topic/1150/串口usb永久权限设置>

### 2.2 获取源码并进入项目目录

首先获取 FishBot V2 源码（源码由课程统一提供），下载后进入项目目录：

```bash
cd fishbot_v2_slam_ros2
```

这个目录就是我们的 **ROS 2 工作空间**。后面所有 `source`、`colcon build`、`ros2 launch` 命令，默认都在这个目录下执行。

工作空间里常见的几个目录：

| 目录 | 作用 |
| --- | --- |
| `src/` | 功能包源码，雷达、底盘、导航、AI 等都在这里 |
| `build/` | 编译中间文件 |
| `install/` | 编译产物，`source install/setup.bash` 加载的就是它 |
| `log/` | 编译和运行日志 |

### 2.3 加载 ROS 2 环境

打开一个新的终端，输入：

```bash
source /opt/ros/humble/setup.bash
```

> **注：** 本教程中提到的“新终端”，默认都在项目目录下打开。

如果提示找不到这个文件，说明 ROS 2 还没有安装。此时执行 `source` 会看到类似下面的报错：

![未安装 ROS 2 时执行 source 的报错](images/env-001.jpg)

可以打开一个新的终端，使用一键安装命令安装：

```bash
wget http://fishros.com/install -O fishros && . fishros
```

### 2.4 编译工作空间

打开新的终端，进入项目目录后执行：

```bash
colcon build
```

第一次编译可能需要几分钟。如果编译成功，最后会看到类似 `Summary: ...` 的统计信息。

#### 如果编译报错：安装依赖

如果编译后出现类似下面的报错，通常是依赖没有安装：

![编译时报依赖缺失](images/env-002.jpg)

![依赖缺失的详细报错](images/env-003.jpg)

先 `cd` 进入你的项目目录（例如 `cd /你的项目路径/fishbot_v2_slam_ros2`），再把下面所有命令复制到一个新终端执行：

```bash
source /opt/ros/humble/setup.bash

sudo apt update
sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox

# 当前机器的 rosdep 尚未初始化
sudo rosdep init
rosdep update

# 安装仓库 package.xml 声明的其余依赖
rosdep install \
  --from-paths src \
  --ignore-src \
  --rosdistro humble \
  -r -y
  
# 安装语音对话依赖
sudo apt install -y python3-pip
python3 -m pip uninstall -y -q sherpa-onnx sherpa-onnx-core && python3 -m pip install --user -q --no-cache-dir --force-reinstall "sherpa-onnx==1.12.40" "sherpa-onnx-core==1.12.40"

# 清理 CMake 缓存并重新构建
colcon build \
  --symlink-install \
  --cmake-clean-cache
  

source install/setup.bash
```

> **注：** 如果你的机器之前已经初始化过 rosdep，执行 `sudo rosdep init` 时可能提示配置文件已存在。这是正常现象，跳过这一行，继续执行后面的 `rosdep update` 即可。

依赖安装完成之后，重新执行一次编译：

```bash
colcon build
```

### 2.5 每个新终端都要 source

编译完成后，工作空间还不能直接使用。**以后每次打开新终端运行 FishBot V2 程序前，都需要先执行：**

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

第一条加载 ROS 2 本身，第二条加载我们刚刚编译出来的 FishBot 功能包。只有两条都执行，终端才能找到 `fishbot_driver`、`fishbot_nav2` 等包。

> **小提示：** 如果嫌每次输入麻烦，可以把这两行写进 `~/.bashrc`。但初学阶段建议手动执行，这样能清楚知道自己当前终端到底加载了什么环境。

### 2.6 验证环境

进入项目目录，确认 `install/` 目录已经生成：

```bash
ls install
```

能看到 `setup.bash` 和各个功能包目录，就说明工作空间编译成功，可以进入下一章连接机器人了。

---

<a id="ch3"></a>

## 第 3 章 连接机器人：三种通信模式

在正式控制 FishBot 之前，先要搞清电脑和机器人之间是怎么通信的。FishBot V2 支持三种方式：

- **AP 模式**：FishBot 创建 Wi-Fi 热点，电脑直接连接机器人；
- **STA 模式**：FishBot 连接现有 Wi-Fi，电脑和机器人通过局域网通信；
- **UART 模式**：不使用 Wi-Fi，直接通过串口有线通信。

你可以通过 OLED 屏幕查看当前通信模式和连接状态。需要切换模式时，在开发板上连续按两次 `ROOT` 键。

当 OLED 显示 `stat=connected`，就说明当前通信已经连接成功。

### 3.1 AP 路由模式（推荐新手使用）

AP 模式可以理解成：**FishBot 自己创建一个 Wi-Fi 热点，电脑直接连接 FishBot。**

电脑使用无线网卡连接这个热点后，就可以通过网络和 FishBot 进行数据通信。AP 模式下：

- Wi-Fi 密码：`88888888`
- 机器人默认 IP：`192.168.4.1`

别忘了把 USB 无线网卡插上电脑。

#### 为什么要用 USB 无线网卡

- **台式机**通常没有内置 Wi-Fi。插上 USB 网卡后，电脑才能连接小车热点，实现电脑与小车通信。
- **笔记本**用 USB 网卡连接小车热点做设备通信，笔记本自带的 Wi-Fi 可以保留用来连接外网，方便查资料、下载代码。
- 如果不用这块 USB 网卡，直接用笔记本自带 Wi-Fi 去连小车热点，笔记本就会断开外网，无法同时上网下载资源。这就是配套 USB 网卡的原因。

![OLED 显示 wifi:ap、stat:connected 与 IP 192.168.4.1](images/env-004.jpg)

![USB 无线网卡](images/env-005.jpg)

#### 不同系统的连接方法

**Linux：** 直接插上网卡后，和正常连接 Wi-Fi 一样，选择 `FISHBOT_9230` 并输入密码即可。

![Linux 下连接机器人热点](images/env-006.jpg)

**Windows：** 插上网卡后，在 Wi-Fi 下拉框中选择网卡对应的热点并连接。

![Windows 下选择无线网卡](images/env-007.jpg)

**虚拟机：** 如果使用虚拟机，可能会出现“网络显示为有线连接”的情况。需要在虚拟机窗口右下角找到“无线网卡”图标（光标悬浮会显示 `Realtek 802.11n NIC`），选择“断开连接（连接虚拟机）”。之后系统设置里会出现 Wi-Fi 选项，选中 `FISHBOT_9230` 即可。

连接成功后，OLED 屏幕会显示 `stat=connected`。

#### 验证连接：启动底盘和雷达

连接成功后，可以用下面的命令启动底盘和激光雷达，验证通信是否正常：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.4.1 \
  port:=8888 \
  odom_debug:=1
```

如果启动成功，雷达会开始旋转，终端会持续输出底盘和雷达数据。

![AP 模式启动底盘和雷达](images/comm-001.jpg)

> **小提示：** 第一次连接建议只开一个终端验证。确认能启动后，按 `Ctrl + C` 停止，再进入下一章正式操作，避免端口被占用。

### 3.2 STA 设备模式

如果说 AP 模式是“FishBot 自己开热点”，那么 STA 模式就刚好反过来：**FishBot 像手机一样，主动连接已有的 Wi-Fi。**

STA 模式下，FishBot 核心板会作为一个普通的网络设备，连接现场已有的 Wi-Fi、路由器或者手机热点。电脑只需要和 FishBot 连接到同一个局域网，就可以通过网络与机器人通信。

> **注意：** FishBot V2 当前只支持 **2.4 GHz Wi-Fi**。例如 `fishros` 可以连接，而 `fishros_5g` 这类只提供 5 GHz 频段的 Wi-Fi 无法连接。手机热点同样需要开启 2.4 GHz 频段：苹果手机可以在个人热点设置里打开“最大兼容性”，其他系统可以在个人热点里选择频段；找不到选项时，根据手机型号查询对应设置方法。

![2.4 GHz 与 5 GHz 频段选择](images/comm-002.jpg)

#### 配置步骤

1. 使用 Type-C 数据传输线，将小车上的 Type-C 口与电脑连接；
2. 打开配置助手：<https://fishros.com/#/config-assistant>，直接选择“4 配置”；
3. 点击“扫描配置”，读取小车当前的配置数据；
4. 将小车配置的 Wi-Fi 名称和密码修改并写入配置，机器人会自动连接该 Wi-Fi。

![配置助手首页](images/comm-003.jpg)

![扫描配置](images/comm-004.jpg)

![修改 Wi-Fi 名称和密码](images/comm-005.jpg)

连接成功后，机器人会从当前局域网获取一个 IP 地址，例如 `192.168.3.141`。**实际 IP 以机器人屏幕显示为准。**

此时启动驱动，需要把 AP 模式命令中的 `192.168.4.1` 换成机器人当前显示的 IP，例如：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.3.186 \
  port:=8889 \
  odom_debug:=1
```

> **注意：** 示例中的 `device_ip` 和 `port` 请以机器人屏幕显示、以及你在配置助手中写入的实际值为准；换一台机器人或换一个网络，IP 都可能不同。

摄像头、麦克风和扬声器等通过网络访问机器人的功能，同样需要把启动参数中的机器人 IP 修改为当前 STA 地址。

如果需要修改相关网络端口，可以通过支持数据传输的 Type-C 线连接电脑和核心板（注意：Type-C 线必须支持数据传输，否则无法识别），然后使用配置助手进行配置：

```text
https://fishros.com/
```

#### STA 模式的特点

STA 模式最大的特点是**支持多台机器人同时接入同一个局域网**。例如：

```text
机器人 A：192.168.3.110
机器人 B：192.168.3.111
```

上位机可以分别启动对应的驱动程序，实现对不同机器人的控制。

**推荐场景：** 多台机器人同时运行、固定实验室或教室环境、机器人需要接入现有局域网、上位机需要同时连接多个 FishBot。

### 3.3 UART 有线模式

UART 模式下，无线通信机制关闭，原本通过 Wi-Fi 传输的数据改为通过串口有线传输。

![UART 有线连接](images/comm-006.jpg)

这种模式主要用于外接计算设备或 DIY 扩展，例如 Linux 主机、开发板、工控机或其他上位机设备。如果使用外接计算板，摄像头也可以直接连接到外接板的 USB 接口，由外接设备完成摄像头驱动、AI 识别、ROS 2 算法和机器人运动控制。

无线模式下底盘驱动使用：

```bash
ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.4.1 \
  port:=8888 \
  odom_debug:=1
```

UART 模式需要改为串口通信方式，例如：

```bash
ros2 run fishbot_driver base_driver --ros-args \
  -p transport_mode:=serial \
  -p serial_port:=/dev/ttyUSB0 \
  -p serial_baudrate:=115200
```

需要重点确认两个参数：

1. **`serial_port`**：串口设备名称。Linux 系统中常见形式为 `/dev/ttyUSB0`，实际串口号需要根据当前电脑识别结果确定。
2. **`serial_baudrate`**：默认波特率为 `115200`。当前支持配置的波特率包括 `9600`、`19200`、`38400`、`57600`、`115200`、`230400`、`460800`、`921600`。如果修改核心板串口波特率，必须保证机器人与上位机配置一致。

UART 驱动启动成功后，后续 ROS 2 控制流程与无线模式基本一致。

**推荐场景：** DIY 用户进行硬件扩展、外接更强的计算设备、外接更高性能摄像头、不希望依赖无线网络，需要机器人数据通过有线方式传输到外部设备。

### 3.4 三种模式对比与选择

| 通信模式 | 连接方式 | 机器人 IP | 典型场景 |
| --- | --- | --- | --- |
| AP 模式 | 电脑直接连接机器人 Wi-Fi | 固定 `192.168.4.1` | 单机调试、无路由器、网络环境较差 |
| STA 模式 | 机器人连接现有 2.4 GHz Wi-Fi | 由局域网分配 | 多机器人、实验室、教室 |
| UART 模式 | 串口有线连接 | 不使用网络 IP | 外接计算板、DIY、AI 扩展 |

如果你暂时不知道应该选哪一种，也不用纠结，可以按下面的方法选择：

- 第一次使用、单台 FishBot 调试 → **AP 模式**；
- 实验室有固定 Wi-Fi、多台机器人一起使用 → **STA 模式**；
- 外接开发板、工控机，或者进行深度 DIY → **UART 模式**。

后面的基础教程主要使用 **AP 模式**进行演示。等连接成功之后，下一章就可以让 FishBot 真正动起来了。

---

<a id="ch4"></a>

## 第 4 章 让机器人动起来

### 4.1 启动底盘和激光雷达

首先打开 FishBot V2 的电源。

根据上一章完成连接后，如果 OLED 显示 `stat=connected`，就说明电脑和 FishBot 已经连接成功。

这里使用最简单的 AP 模式进行演示。注意：一定要在电脑上插上配套的 USB 无线网卡。

> **提示：** 本章会反复打开新终端。如果新终端里提示找不到 `ros2` 命令，先按 [2.5 节](#25-每个新终端都要-source) 执行两条 `source` 命令（`source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`）。

打开一个新的终端，进入 FishBot 工作空间，然后将下面的命令一起粘贴到终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py device_ip:=192.168.4.1 port:=8888 odom_debug:=1
```

启动成功后，可以看到 FishBot 上面的激光雷达开始旋转，终端也会持续输出数据。这说明底盘和雷达驱动已经启动成功。

![底盘和雷达启动成功](images/teleop-001.jpg)

如果出现类似下面的报错，注意检查 FishBot 是否连接成功、IP 是否正确：

![启动失败示例](images/teleop-002.jpg)

### 4.2 键盘控制

重新打开一个新的终端，输入：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

![teleop_twist_keyboard 启动界面](images/teleop-003.jpg)

第一次控制机器人时，千万不要着急让它“起飞”。建议先多按几次：

- `x`：减小线速度
- `c`：减小角速度

把机器人的速度降低到 `0.1 m/s` 左右，这样第一次操作会更安全。

![键盘控制速度调节](images/teleop-004.jpg)

常用按键如下：

| 按键 | 作用 |
| --- | --- |
| `i` | 前进 |
| `,` | 后退 |
| `j` | 左转 |
| `l` | 右转 |
| `k` | 停止 |
| `q` / `z` | 整体加速 / 减速 |
| `w` / `x` | 线速度加 / 减 |
| `e` / `c` | 角速度加 / 减 |

现在我们已经可以控制 FishBot 到处跑了。不过还有一个问题：**FishBot 怎么知道自己走了多远、转了多少度？** 这就要用到里程计。

### 4.3 查看里程计信息

FishBot 的轮子上带有编码器，可以记录轮子的转动情况。底盘会结合编码器数据和机器人的运动学模型，估算机器人移动了多远、旋转了多少角度，并将结果通过 `/odom` 话题发布出来。

重新打开一个终端，输入：

```bash
ros2 topic echo /odom --field pose.pose
```

就可以实时查看机器人当前的位姿信息：

![查看 /odom 位姿](images/teleop-005.jpg)

- `position`：机器人相对于 `odom` 坐标系的位置估计；
- `orientation`：机器人当前的姿态和朝向（四元数）。

> **注意：** `/odom` 中的数据是通过轮子编码器计算出来的位姿估计值，并不代表机器人在真实世界中的绝对位置。随着机器人不断运动，轮子打滑、轮径误差等因素都会让里程计逐渐产生误差。

只看数字可能还不够直观。接下来，我们把数据放到 RViz2 里看看。

### 4.4 用 RViz2 可视化里程计

打开一个新的终端，输入：

```bash
rviz2
```

然后完成下面四步：

1. 把 `Fixed Frame` 修改为 `odom`；
2. 点击 `Add`；
3. 切换到 `By Topic`，选择 `odom`；
4. 点击 `OK`。

![在 RViz2 中添加 odom](images/teleop-006.jpg)

接着修改 `odom` 的订阅模式：展开 `odom` 话题，把 `Reliable` 修改为 `Best Effort`。修改成功后，右侧会出现里程计箭头。

![修改 QoS 为 Best Effort](images/teleop-007.jpg)

此时控制小车移动，你将在 RViz2 中实时看到小车的轨迹，这就是里程计。

![RViz2 中的里程计轨迹](images/teleop-008.jpg)

如果你的 RViz2 缺少对应的显示插件，可以尝试安装：

```bash
sudo apt install ros-humble-rviz-imu-plugin
```

### 4.5 本章小结

到这里，我们已经可以通过键盘控制 FishBot 前进、后退和旋转，同时也第一次认识了非常重要的数据——里程计 `/odom`。

FishBot 会根据轮子编码器和底盘运动学模型，不断估算“走了多远、转了多少角度”。但轮径误差、轮距误差、机械安装误差，甚至轮子轻微打滑，都会让轮式里程计产生偏差。

如果后面发现建图出现明显重影、导航定位总是偏，除了检查雷达和场地，也可以进一步了解项目中的里程计校准工具：

```text
src/fishbot_odom_calibration/README.md
```

它通过对比 `/odom` 与 RF2O 激光里程计来评估轮式里程计的误差，适合在掌握基础操作之后再做。

下一章，我们先换一种更轻松的控制方式——蓝牙手柄。

---

<a id="ch5"></a>

## 第 5 章 蓝牙手柄遥控

### 5.1 使用前提

前面已经学会了用键盘控制 FishBot。这一章解锁一种更方便的控制方式——**蓝牙手柄遥控**。有了手柄，就不用一直守在电脑前敲键盘，只需要完成一次手柄地址配置，就可以通过摇杆控制 FishBot 前进、后退和转弯。

使用前先确认两件事：

1. **固件版本为 V1.0.5 或更高。** 如果低于这个版本，请先参考 [1.4 节](#14-固件烧录需要更新时再做) 烧录固件；烧录完成后，V1.0.5 及之后的固件可以在屏幕上查看手柄地址。
2. **FishBot 的天线已经接好。** FishBot 的 Wi-Fi 和蓝牙共用一根天线。如果后面遇到遥控距离短、通信丢包严重，优先检查天线是否安装到位。

### 5.2 配置手柄地址

连接步骤如下：

1. 使用 **Type-C 数据传输线**，将小车上的 Type-C 口与电脑连接。注意：一定要用能传数据的线，否则后面无法配置。
2. 打开配置助手：<https://fishros.com/#/config-assistant>，直接选择“4 配置”。

![配置助手选择“4 配置”](images/ble-001.jpg)

3. 点击“扫描配置”，读取小车当前的配置数据。

![扫描当前配置](images/ble-002.jpg)

4. 找到 `ble_addr` 参数，把蓝牙遥控器背面的设备地址填入调试助手，点击“写入”。这里只需要填写**四位数字**。

![填写 ble_addr](images/ble-003.jpg)

![写入配置](images/ble-004.jpg)

5. 写入完成后，重启 FishBot，并打开蓝牙手柄。

听到语音播报“**蓝牙已连接**”，就说明手柄和 FishBot 成功连接了。

![固件 V1.0.5 及以上可在屏幕查看手柄地址](images/ble-005.jpg)

> **小提示：** 如果没有连接成功，先检查 `ble_addr` 是否与手柄背面的设备地址一致，再确认 FishBot 重启后手柄是否已经开机。

### 5.3 手柄按键介绍

连接成功之后，先别急着让 FishBot 跑起来，先认识一下手柄上的常用按键。

#### 手柄正面

![蓝牙手柄正面按键](images/ble-006.jpg)

| 按键 | 作用 |
| --- | --- |
| 蓝牙开关键（长按） | 打开或关闭手柄 |
| `START` | 切换蓝牙控制数据的发送与停止：单击一次开始发送，再单击停止发送 |
| `SELECT` | 切换底盘运动学模型：`diff_2wd`（差速二驱）、`diff_4wd`（差速四驱）、`mecnum`（麦克纳姆轮） |
| 摇杆 1（左摇杆） | 前后推动控制线速度（前进/后退）；左右推动只有在麦克纳姆轮模式下才能横向移动 |
| 摇杆 2（右摇杆） | 左右推动控制角速度（左转/右转） |

> **说明：** 个别资料里也会把二驱、四驱写成 `2wd_diff`、`4wd_diff`。以 OLED 屏幕实际显示的 `diff_2wd`、`diff_4wd` 为准，两者指的是同一种模型。

两个摇杆还可以配合使用。例如向前推动左摇杆，同时向左推动右摇杆，FishBot 就可以一边前进一边左转，实现更灵活的运动控制。

#### 手柄前面按键

除了控制方向，还可以通过 `L1`、`L2`、`R1`、`R2` 调整速度。

![手柄前面按键](images/ble-007.jpg)

**线速度调节（`L1`、`L2`）**

- `L1`：增加线速度，每次增加 10%；
- `L2`：降低线速度，每次减少 10%；
- 默认线速度 `0.50 m/s`，最大 `0.50 m/s`，最小 `0 m/s`。

**角速度调节（`R1`、`R2`）**

- `R1`：增加角速度，每次增加 10%；
- `R2`：降低角速度，每次减少 10%；
- 默认角速度 `1.00 rad/s`，最大 `3.00 rad/s`，最小 `0 rad/s`。

> **小提示：** 第一次使用手柄时，建议先降低运动速度，再慢慢推动摇杆，熟悉 FishBot 的运动方向。尤其是调整角速度后，转弯速度可能明显变化，记得给小车留出足够空间。

### 5.4 用手柄控制 FishBot

使用步骤如下：

1. 先打开 FishBot 电源，等待小车正常启动；
2. 长按手柄蓝牙开关键，听到语音播报“蓝牙已连接”（不同固件版本的提示语可能略有差异），表示手柄已连接；
3. **单击 `START` 按键**，关闭急停状态，手柄才能向 FishBot 发送控制数据；
4. 根据实际底盘类型，**单击 `SELECT` 按键**选择对应的运动学模型：
   - `diff_2wd`：差速二驱底盘；
   - `diff_4wd`：差速四驱底盘；
   - `mecnum`：麦克纳姆轮底盘。
5. 推动摇杆控制 FishBot。

> **注意：** 手柄会在小车启动后的 **10 秒内**自动连接。如果没有连接成功，可以用下面两种方式重连：
>
> - 重启小车：重启电源开关，或按一次 `RST` 键；
> - 长按 `BOOT` 键。

> **注意：** 再次按下 `START` 会停止蓝牙控制数据的发送。如果发现摇杆没有反应，先检查当前是否处于允许控制的状态。

手柄的控制逻辑和前面学过的 ROS 2 键盘控制基本一致，可以对照下表操作：

| ROS 2 键盘指令 | 遥控器按键 | 控制行为 |
| --- | --- | --- |
| `W` | `L1` | 增加线速度 |
| `X` | `L2` | 降低线速度 |
| `E` | `R1` | 增加角速度 |
| `C` | `R2` | 降低角速度 |
| `I` | 摇杆 1 向前 | 直线前进 |
| `,` | 摇杆 1 向后 | 直线后退 |
| `J` | 摇杆 2 向左 | 原地左转 |
| `L` | 摇杆 2 向右 | 原地右转 |
| `U` | 摇杆 1 向前、摇杆 2 向左 | 前进左转弯 |
| `O` | 摇杆 1 向前、摇杆 2 向右 | 前进右转弯 |
| `M` | 摇杆 1 向后、摇杆 2 向左 | 后退左转弯 |
| `.` | 摇杆 1 向后、摇杆 2 向右 | 后退右转弯 |

### 5.5 本章小结

到这里，我们就成功使用蓝牙手柄控制 FishBot 了。以后不管是测试底盘运动，还是带着 FishBot 在房间里慢慢探索，都可以直接用手柄操作，比键盘更方便。

第一次用手柄控制时，建议把 FishBot 放在平坦、空旷的地面上，从较低速度开始测试；确认前进、后退和转弯方向都正常后，再逐步提高速度。

下一章，我们进入本项目最核心的功能之一——**激光雷达建图**。

---

<a id="ch6"></a>

## 第 6 章 激光雷达建图

在开始建图之前，先确认底盘里程计和雷达数据正常。如果发现里程计误差较大，可以参考 `src/fishbot_odom_calibration/README.md` 进行校准。

建图的目的，就是让 FishBot 一边移动、一边使用激光雷达扫描周围环境，最终生成一张可以用于后续导航的二维地图。

> **小提示：** 第一次建图，建议选择一个相对封闭、障碍物比较明显的房间进行测试。
>
> 尽量不要选择大面积玻璃门、落地窗特别多的环境，因为激光雷达照射到玻璃后可能出现穿透、反射等情况，从而影响地图效果。
>
> 同时，建图过程中尽量不要频繁移动桌椅、纸箱等大型物体，否则也可能影响地图的一致性。

### 6.1 启动底盘和雷达

首先，启动 FishBot 的底盘和激光雷达。

> **注意：** 需要把之前打开过的终端都按 `Ctrl + C`，然后全部关闭。不关闭可能会导致端口被占用。

打开一个新的终端，进入 FishBot 工作空间，然后输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.4.1 \
  port:=8888 \
  odom_debug:=0
```

这里把 `odom_debug` 设为 `0`，减少调试输出，方便后面观察建图日志。

### 6.2 检查雷达和里程计

正式开始建图之前，先检查雷达和里程计数据是否正常。

新打开一个终端，输入：

```bash
ros2 topic hz /scan
```

再打开一个新的终端，确认里程计有持续数据：

```bash
ros2 topic hz /odom
```

两个话题都有稳定的频率输出后，再开始建图。这样如果后面地图出现问题，也能减少很多排查工作。

### 6.3 启动 SLAM

雷达和里程计都正常之后，就可以启动 SLAM 建图节点了。

打开一个新的终端，进入 FishBot 工作空间并输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_slam slam_launch.py
```

启动成功后，SLAM 节点会开始接收激光雷达和机器人运动数据，并不断计算机器人的位置、构建周围环境地图。

### 6.4 打开 RViz2

接下来，用 RViz2 看看 FishBot 到底“看”到了什么。

打开一个新的终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2
```

在 RViz2 中添加两个显示项：

```text
Map        /map
LaserScan  /scan
```

其中：

- `Map` 用来显示 SLAM 实时生成的地图；
- `LaserScan` 用来显示激光雷达当前扫描到的环境信息。

![在 RViz2 中添加 Map 和 LaserScan](images/slam-001.jpg)

![添加后的显示效果](images/slam-002.jpg)

> **PS：** 第一次配置完成后，可以把当前 RViz2 配置保存下来。这样下次再打开 RViz2 时，就不用重新添加 `Map` 和 `LaserScan` 了。

![保存 RViz2 配置](images/slam-003.jpg)

正常情况下，即可看到雷达点云和正在生成的地图：

![RViz2 中的雷达点云与地图](images/slam-004.jpg)

### 6.5 开始建图

接下来，就可以正式带着 FishBot“认识新家”了。

将 FishBot 放在地面上，通过键盘遥控方式（如果忘记了，可参考 [第 4 章](#ch4)）让机器人慢慢在房间中移动。移动过程中，一边观察 RViz2 中地图的变化。

你会看到，随着 FishBot 不断探索周围环境，一张完整的二维地图也会慢慢被“画”出来。

![建图过程中的地图](images/slam-005.jpg)

> **小提示：** 建图过程中建议让 FishBot 始终在地面上正常行驶，不要直接拿起机器人移动。
>
> 因为 SLAM 建图会使用机器人的运动信息。如果拿着机器人移动，轮式里程计和机器人真实运动可能对不上，从而影响建图效果。

如果房间的墙壁、障碍物轮廓都比较清晰，而且没有明显的重影、错位，说明地图基本建成功了。

### 6.6 保存地图

地图建好之后，先让 FishBot 停下来。

接下来打开一个新的终端，将刚刚建立好的地图保存下来：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
mkdir -p src/fishbot_nav2/maps

ros2 run nav2_map_server map_saver_cli \
  -f "$PWD/src/fishbot_nav2/maps/fishbot_map"
```

成功后会生成两个地图文件：

```text
fishbot_map.yaml
fishbot_map.pgm
```

它们分别有什么作用？

- `fishbot_map.pgm`：保存地图的图像数据；
- `fishbot_map.yaml`：保存地图分辨率、原点位置、地图文件路径等配置信息。

这两个文件需要放在一起使用，所以记得都要保存好。

> **小提示：** 项目里的 `src/fishbot_nav2/maps/fishbot_map.*` 预置的是一张**融合地图**（SLAM 实测挡板 + CAD 车道内容，导航默认加载它），原始 SLAM 扫描在 `map/slam_raw/fishbot_map_slam_raw.*`（重跑融合的输入）。上面的保存命令会把它替换成这次 SLAM 建出的地图；如果之后还要用原来的融合图，建议先把 `fishbot_map.*` 另存一份，或者把保存文件名换成 `slam_map`，启动导航时再用 `map:=.../slam_map.yaml` 指定。重新融合的方法见 `map/README.md` §12。

建图完成后，重新构建一下项目，让地图生效。打开新的终端，输入：

```bash
colcon build
```

### 6.7 本章小结

现在，FishBot 已经把周围的环境“记”下来了。不过，只有地图还不够。

下一章，我们将使用刚刚保存好的这张地图，给 FishBot 指定一个目标位置，看看它能不能自己规划路线并跑过去。

---

<a id="ch7"></a>

## 第 7 章 Nav2 自主导航

上一章已经成功建好地图。这一章使用这张地图，指挥 FishBot 去你想让它去的地方，完成**自主导航**。

### 7.1 准备地图

开始导航之前，先确认上一章保存的地图文件已经存在。在工作空间中检查下面两个文件：

```text
src/fishbot_nav2/maps/fishbot_map.yaml
src/fishbot_nav2/maps/fishbot_map.pgm
```

其中：

- `fishbot_map.pgm`：保存地图的图像数据；
- `fishbot_map.yaml`：保存地图分辨率、原点位置等配置信息。

这两个文件需要同时存在，Nav2 才能正常加载之前建立好的地图。

### 7.2 启动底盘和雷达

地图准备好之后，先把 FishBot 的底盘和激光雷达启动起来。

> **注意：** 如果之前的终端还在运行，不要重复开启。先按 `Ctrl + C` 停止旧节点。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver base_laser.launch.py \
  device_ip:=192.168.4.1 \
  port:=8888 \
  odom_debug:=0
```

启动成功后，FishBot 会开始发布底盘里程计和激光雷达数据，为后面的定位和导航做好准备。

### 7.3 启动 Nav2 导航

接下来，再打开一个新的终端，进入 FishBot 工作空间并输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_nav2 fishbot_navigation.launch.py \
  map:="$PWD/src/fishbot_nav2/maps/fishbot_map.yaml" \
  params_file:="$PWD/src/fishbot_nav2/params/fishbot_nav2.yaml" \
  use_sim_time:=False
```

启动完成后，会自动打开 RViz2，并加载上一章保存的地图。

这时候 Nav2 已经运行起来了，不过它还不知道：**FishBot 现在到底在地图的哪个位置？** 所以接下来，需要告诉机器人它当前的初始位置。

### 7.4 设置机器人初始位置

在 RViz2 顶部工具栏中找到并点击 `2D Pose Estimate`。

然后在地图中找到 FishBot 当前实际所在的位置：

![点击 2D Pose Estimate 设置初始位姿](images/nav-001.jpg)

尽量让 RViz2 中机器人的位置和朝向与真实 FishBot 保持一致。设置完成后稍等几秒钟，让 AMCL 根据激光雷达数据完成定位。

> **小提示：** 如果地图中没有明显的参照物，不太容易判断 FishBot 当前的位置，可以先把机器人放回建图时的起始位置。这样更容易确定机器人在地图中的初始位置和朝向，也能降低第一次定位的难度。

### 7.5 发送导航目标

定位完成之后，就可以正式给 FishBot 下达导航任务了。

在 RViz2 顶部工具栏中点击 `Nav2 Goal`，然后：

1. 在地图中选择你希望 FishBot 前往的位置；
2. 按住鼠标拖动，设置机器人到达目标点后的朝向；
3. 松开鼠标，发送导航目标。

第一次测试时，建议先选择距离机器人 `0.5～1 m` 左右、周围比较空旷的位置。

目标发送成功后，如果一切正常，可以在 RViz2 中看到 Nav2 规划出的导航路径：

![Nav2 规划路径并前往目标点](images/nav-002.jpg)

随后，FishBot 就会沿着规划路径自动行驶，并最终到达目标位置。

如果机器人能够正常规划路径，并顺利运动到目标点，那么 FishBot 的自主导航就已经成功跑起来了。

### 7.6 本章小结

到这里，我们已经完成了机器人最基础、也是非常重要的两个能力：**建图和自主导航**。

现在，FishBot 已经可以认识周围的环境、构建地图，并根据设置的目标点自主规划路径，前往指定位置。

在进入 AI 部分之前，我们先把导航能力用到一个非常实用的场景——让 FishBot 自己回到充电桩充电。

---

<a id="ch8"></a>

## 第 8 章 自动回充

前面我们已经完成了建图和导航。现在可以解锁一个非常实用、也很有“机器人感”的功能——**自动回充**。

想象一下：FishBot 电量不足时，不需要你把它抱到充电桩旁边，而是自己导航到充电桩附近、搜索桩的位置、调整车尾方向，最后倒车接触充电。这一章我们就一步一步把这个过程跑起来。

### 8.1 自动回充是怎么完成的

正式操作之前，先理解整个流程。自动回充大致分为五步：

1. **导航到充电桩附近**：Nav2 先把 FishBot 导航到提前保存好的“桩前位置”；
2. **搜索充电桩**：FishBot 原地旋转，通过激光雷达寻找并锁定充电桩上的 V 形目标；
3. **调整到中心位置**：机器人移动到充电桩中心线附近，并进一步微调；
4. **调整车尾并倒车**：让车尾对准充电桩，慢慢倒车靠近；
5. **确认充电**：检测到稳定的充电反馈后，自动回充完成。

整个过程可以概括成一句话：**先粗导航，再精对准，最后倒车接触**。理解了这个框架，后面看到各种状态就不会晕。

### 8.2 安装弹簧对桩板

第一次使用前，需要把弹簧对桩板安装到车尾。

1. 取出弹簧对桩板，安装在车尾（**没有视觉模组的方向**）。根据预留的螺丝孔位，按下图方向对上，注意 Type-C 方向在右边。

![弹簧对桩板安装方向](images/dock-001.jpg)

2. 将对桩板上的线插到开发板上。注意：**有纹路的方向朝上**，接口是防反插的，插反会插不进去。

![对桩板接线](images/dock-002.jpg)

3. 使用 Type-C 数据线插在充电桩的 Type-C 接口上，充电桩即可供电。

![充电桩 Type-C 供电](images/dock-003.jpg)

> **注意：** 安装完成后，确认对桩板没有松动。自动回充时机器人会反复倒车接触，如果对桩板位置偏移，接触会对不准。

### 8.3 检查地图

自动回充依赖 Nav2 导航到桩前位置，所以**地图和定位必须准确**。

先确认当前环境的地图已经创建完成，并且地图和现场环境基本一致。项目默认使用的地图是：

```text
src/fishbot_nav2/maps/fishbot_map.yaml
```

如果还没有完成建图，请先回到 [第 6 章](#ch6) 完成建图和地图保存。

> **小提示：** 地图不准，后面的导航、搜索和对准都会跟着偏。自动回充失败时，先别怀疑回充算法，优先检查地图和初始定位。

### 8.4 保存桩前导航点

接下来要告诉 FishBot：**充电桩大概在哪里**。以后每次自动回充，FishBot 会先导航到这个位置，再进行精细搜索和对准。这个位置叫作**桩前导航点**。

#### 第一步：摆放充电桩和 FishBot

将充电桩放置好。建议靠墙放置，或者用固定支撑固定，避免 FishBot 倒车接触时把充电桩推走或撞歪。

然后把 FishBot 放到充电桩前方，让**车尾的充电弹簧对准充电桩正中心**，如下图所示：

![充电桩与机器人的初始摆放](images/dock-004.jpg)

> **注意：** 这个位置非常重要。后面保存的桩前导航点，就是 FishBot 每次自动回充时首先要到达的位置。

#### 第二步：启动相关节点

位置摆放完成后，先编译一次：

```bash
colcon build
```

然后打开一个新的终端，进入 FishBot 工作空间，输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_auto_dock auto_dock_test.launch.py detect_only:=true
```

启动后会同时运行：底盘驱动、激光雷达、TF、地图服务、AMCL 定位、Nav2、RViz 和充电检测节点。

#### 第三步：在 RViz 中设置初始位姿

上一步启动后，会自动打开一个 RViz。

先将 RViz 的 `Fixed Frame` 设置为 `map`，确认地图和激光扫描显示正常。

![RViz 中设置 Fixed Frame 为 map](images/dock-005.jpg)

点击 `2D Pose Estimate`，在地图中机器人实际所在位置按下鼠标，拖动箭头到车头实际朝向，再松开，完成初始位姿设置。

> **小提示：** 一定要尽量按照 FishBot 在现实中的实际位置设置，不要随便在地图上点一个位置。初始位置越准确，后面的导航和自动回充就越稳定。

![用 2D Pose Estimate 设置初始位姿](images/dock-006.jpg)

保持机器人静止，检查激光点与地图墙面是否贴合。如果有明显错位，需要重新设置位置和朝向。

![检查激光点与地图墙面是否贴合](images/dock-007.jpg)

程序里设置了初始位姿自动修正，设置完成后可以**稍等约 10 秒**，让系统自动修正。但要注意：初始位姿偏差过大时，仍然可能无法修正，所以第一步还是要尽量设准。

#### 第四步：把 FishBot 调整到合适位置

接下来使用键盘控制 FishBot。打开一个新的终端：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

启动键盘控制后，先按 `x` 降低运动速度，再按 `i` 控制 FishBot 缓慢直行。将机器人调整到：**车尾充电弹簧距离充电桩大约 40 cm**。

> **注意：** 调整位置时，请使用键盘或遥控器控制机器人运动，**不要直接把机器人拿起来移动**。
>
> FishBot 会通过轮式里程计记录自己的运动。直接搬动机器人时，机器人实际位置变了，但里程计不知道，就会导致内部记录的位置和真实位置对不上，影响后面的定位和自动回充。

#### 第五步：保存桩前导航点

位置调整完成后，让 FishBot 保持静止。

重新打开一个终端，输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run fishbot_auto_dock save_staging_pose
```

执行完成后，当前位置就会被保存为桩前导航点。

![保存桩前导航点](images/dock-008.jpg)

保存之后，记得重新构建，让桩前导航点生效：

```bash
colcon build
```

以后启动自动回充时，FishBot 会先通过 Nav2 自动导航到这个位置，再开始搜索充电桩、调整方向和倒车。

> **注意：** 桩前导航点保存以后，尽量不要再移动充电桩。这个点是按当前充电桩位置设置的；如果移动了充电桩，就需要重新执行本节操作，保存新的桩前导航点。

到这里，第一次使用自动回充需要完成的准备工作就完成了。

下面正式测试。继续之前，记得把前面打开的终端按 `Ctrl + C` 停止并关闭，避免重复启动节点导致冲突。

### 8.5 启动回充节点

打开一个新的终端，进入 FishBot 工作空间，输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_nav2 auto_dock_test.launch.py
```

启动后会运行底盘、Nav2、RViz 和自动回充相关节点，并打开一个新的 RViz 窗口。

> **说明：** `fishbot_nav2` 里的这个 launch 是兼容入口，实际启动的是 `fishbot_auto_dock` 包中的回充流程；它与上一节 `fishbot_auto_dock auto_dock_test.launch.py` 使用的是同一套节点，区别只是这一条不传 `detect_only`，会进入完整回充流程。

#### 设置机器人初始位置

和前面的导航一样，首先要告诉系统：FishBot 现在在哪里？

在 RViz 中点击 `2D Pose Estimate`，根据机器人在现实中的实际位置，在地图中设置 FishBot 的位置和车头方向。设置完成后，观察激光扫描和地图中的墙面是否贴合。

建议稍等约 10 秒，让系统自动修正，等激光和地图基本贴合后再继续。

### 8.6 查看回充状态

正式开始回充之前，先打开一个终端专门观察 FishBot 当前在做什么：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /docking/status
```

这个终端建议一直留着。FishBot 开始回充后，可以通过它实时看到机器人执行到了哪一步。

自动回充过程中可能看到的状态如下：

| 状态 | 含义与预期动作 |
| --- | --- |
| `IDLE` | 待命；`detect_only:=true` 时只做检测，处于 `Ready` 时可发起回充 |
| `NAVIGATING` | Nav2 导航到桩前 |
| `STAGING_REACHED` | 仅导航测试到达；完整回充不会在这里等待 |
| `SEARCHING` | 原地旋转搜索并锁定 V 形目标 |
| `CENTERING` | Nav2 移动到充电桩中心线附近 |
| `CENTERLINE_TRIMMING` | 激光保护下微调位置 |
| `ALIGNING` | 调整车尾朝向 |
| `REVERSING` | 倒车接近标定接触位置 |
| `WAITING_FOR_CHARGE` | 已停车，等待稳定充电反馈 |
| `CHARGING` | 已确认稳定充电反馈 |
| `FAILED` | 本次任务失败，检查附带原因 |
| `CANCELLED` | 本次任务已取消 |

一次完整的自动回充，正常情况下大致会经历：

```text
IDLE
  ↓
NAVIGATING
  ↓
SEARCHING
  ↓
CENTERING
  ↓
CENTERLINE_TRIMMING
  ↓
ALIGNING
  ↓
REVERSING
  ↓
WAITING_FOR_CHARGE
  ↓
CHARGING
```

看着这些状态变化，就能很直观地知道 FishBot 当前是在找位置、找充电桩、调方向，还是已经开始充电。如果回充出现问题，这里的状态也是排查问题时最重要的信息。

### 8.7 发起自动回充

开始之前，先确认下面几件事：

- FishBot 当前地图定位正常；
- 第一次使用所需的桩前导航点已经保存；
- FishBot 当前没有在充电；
- 没有其他导航任务正在运行；
- 没有其他节点持续向机器人发送速度控制命令；
- FishBot 到充电桩之间的通道没有明显障碍物。

确认无误后，打开一个新的终端，输入：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /docking/start std_srvs/srv/Trigger {}
```

调用成功后，FishBot 就会开始执行自动回充任务。

![发起自动回充](images/dock-009.jpg)

这时回到查看状态的终端：

```bash
ros2 topic echo /docking/status
```

一边观察 FishBot 的实际运动，一边看状态一步一步变化：

```text
导航到充电桩附近 → 搜索充电桩 → 调整位置 → 调整车尾方向 → 倒车 → 等待充电反馈
```

当终端最终出现：

```bash
CHARGING: Battery charging status stable
```

就说明 FishBot 已经检测到稳定的充电状态，自动回充成功。

### 8.8 本章小结

这一章完成了自动回充。第一次测试如果没有一次成功，也不用着急——自动回充涉及地图定位、导航、充电桩位置、机器人姿态和最终倒车对准等多个环节，本来就是整个项目里最容易“卡住”的功能之一。

遇到问题时，重点观察 `/docking/status`：看机器人停在哪一个状态，再针对这个阶段检查地图、定位、桩的位置或通道障碍物。

走到这里，FishBot 已经能自己建图、自己导航、自己回充了。接下来，我们给它加上“大脑”和“耳朵嘴巴”——接入大模型，让它能听懂你说话。

---

<a id="ch9"></a>

## 第 9 章 AI 大模型准备

前面的章节，我们让 FishBot 学会了“走路”——建图、导航、回充，都属于运动能力的范畴。

从这一章开始，我们给它加上“大脑”：接入阿里云百炼的大模型，让它能听懂人话、能回答问题，后面还能结合摄像头“看懂”画面。

这一章先把账号和 API Key 准备好。暂时不启动机器人，只要在电脑上完成即可。

### 9.1 注册阿里云百炼账号

在阿里云百炼平台注册账号：

<https://bailian.console.aliyun.com/cn-beijing#/home>

![阿里云百炼首页](images/ai-001.jpg)

首次使用可以选择**免费额度**进行测试，后面如果有付费模型需求，可以自行购买。

本项目里：

- 文本模型使用 `qwen3.7-plus`；
- 多模态模型使用 `qwen3-vl-plus`。

你可以根据自己的情况和预算选用。注册后可以在平台里查看当前支持的免费模型，并按需开启。

![查看并开启免费模型](images/ai-002.jpg)

### 9.2 创建并保存 API Key

在首页选择 `API KEY`，进入后创建新的 API Key。

![进入 API KEY 页面](images/ai-003.jpg)

![创建 API Key](images/ai-004.jpg)

![填写创建信息](images/ai-005.jpg)

![创建完成并保存 API Key](images/ai-006.jpg)

> **注意：API Key 只会在创建时完整显示一次，一定要当场下载或复制保存。** 关闭页面后就无法再次查看完整 Key，只能重新创建。

### 9.3 测试 API Key 是否可用

打开一个终端，把下面的代码整段复制进去。**只需要把 `OPENAI_API_KEY` 换成你自己的 Key**，其余保持不变：

```bash
OPENAI_BASE_URL="https://dashscope.aliyuncs.com/compatible-mode/v1"
OPENAI_API_KEY="请更换为自己的API-KEY,我们在上个步骤注册以sk开头key"
OPENAI_VISION_MODEL="qwen3.7-plus"
curl -sS "${OPENAI_BASE_URL}/chat/completions" \
  -H "Authorization: Bearer ${OPENAI_API_KEY}" \
  -H "Content-Type: application/json" \
  -d '{
    "model": "'"${OPENAI_VISION_MODEL}"'",
    "messages": [
      {
        "role": "user",
        "content": "你好，请用一句话介绍自己。"
      }
    ]
  }'
```

> **说明：** 这段测试脚本里的变量名是 `OPENAI_VISION_MODEL`，但这里调用的是文本模型 `qwen3.7-plus`。变量名沿用示例即可，不影响测试结果。

如果一切正常，终端会返回一段 JSON，其中 `choices[0].message.content` 就是模型的回答。

![curl 测试成功返回](images/ai-007.jpg)

如果没有回复，优先检查两件事：

1. `OPENAI_API_KEY` 是否填成了自己的 Key，是否以 `sk` 开头；
2. `OPENAI_VISION_MODEL` 是否填写正确、账号是否有该模型的权限。

### 9.4 安全提醒

API Key 相当于你账号的“密码”，请务必注意：

- 不要把 Key 写进要提交到 Git 的代码、配置文件或截图里；
- 不要在公开的群聊、论坛里粘贴完整 Key；
- 如果怀疑泄露，立即在百炼控制台删除旧 Key，重新创建一个。

下一章，我们就把这个 Key 配置到机器人上，让 FishBot 开口说话。

---

<a id="ch10"></a>

## 第 10 章 AI 语音对话

这一章要实现的效果是：你对着 FishBot 说“你好，小鱼”，它回答“我在”；你接着提问，它通过扬声器把大模型的回答播报出来。

整个链路可以简单理解为：

```text
麦克风采集 → 语音识别（ASR）→ 大模型理解与生成 → 语音合成（TTS）→ 扬声器播放
```

我们不需要自己训练模型，只需要把已经写好的节点启动起来，再把 API Key 配置好。

### 10.1 配置 API Key

打开终端，设置刚刚申请的 API Key：

```bash
export DASHSCOPE_API_KEY='你的 API Key'
```

如果后面经常使用，建议直接写入系统环境变量：

```bash
# 1. 写入 ~/.bashrc
echo 'export DASHSCOPE_API_KEY="替换为你自己的key"' >> ~/.bashrc

# 2. 立即生效
source ~/.bashrc

# 3. 检查是否配置成功
echo $DASHSCOPE_API_KEY
```

把 `sk-xxx` 替换成你自己的 API Key。

> **注意：** 请不要把 API Key 提交到 Git 仓库，也不要出现在公开的代码、配置文件或截图中。

### 10.2 启动机器人音频驱动

首先启动 FishBot 的麦克风和扬声器驱动。打开一个新的终端，进入工作空间：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run fishbot_driver audio_driver --ros-args \
  -p device_ip:=192.168.4.1 \
  -p mic_port:=8886 \
  -p spk_port:=8885 \
  -p local_mic_port:=8886 \
  -p device_audio_rate:=8000 \
  -p ros_audio_rate:=16000
```

这里使用的是 AP 模式，所以机器人 IP 为 `192.168.4.1`。如果使用 STA 模式，需要修改为 FishBot 当前实际 IP。

几个参数的含义：

| 参数 | 含义 |
| --- | --- |
| `device_ip` | 机器人 IP；AP 模式固定 `192.168.4.1`，STA 模式填屏幕显示地址 |
| `mic_port` | 机器人麦克风端口 |
| `spk_port` | 机器人扬声器端口 |
| `local_mic_port` | 本机麦克风端口 |
| `device_audio_rate` | 机器人端音频采样率 |
| `ros_audio_rate` | ROS 2 中使用的音频采样率 |

### 10.3 启动本地语音服务

新开一个终端，启动本地语音服务：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sherpa_onnx_ros2 sherpa_voice.launch.py
```

启动后需要等待语音模型加载完成。模型加载需要一点时间，不要急着说话，等终端不再滚动、出现就绪提示后再进行下一步。

### 10.4 启动 AI 对话节点

再新开一个终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_ai_dialog ai_dialog.launch.py
```

当终端出现：

```bash
LLM dialog node started
```

说明 AI 对话节点已经启动成功。

### 10.5 开始语音对话

现在可以开始对话了。站到距离机器人约 **0.5～1 m** 的位置，清晰地说出唤醒词：

```text
你好，小鱼
```

机器人会回答：

```text
我在
```

听到“我在”后，在约 **10 秒内**提出问题，例如：

```text
请用一句话介绍自己
```

稍等片刻，机器人会通过扬声器播放 AI 的回答。

> **注意：** 下一轮对话需要**重新说唤醒词**。也就是说，每次提问前都要先“你好，小鱼”，等它回答“我在”，再问问题。

> **说明：** “你好，小鱼”是程序内置的唤醒词，按原样说即可，不需要给机器人改名。它只用于唤醒语音链路，不影响其他功能。

### 10.6 常见问题与小结

如果唤醒没有反应，可以按下面的顺序检查：

1. **API Key 是否生效。** 在启动 AI 对话节点的同一个终端里执行 `echo $DASHSCOPE_API_KEY`，确认不是空值。
2. **音频驱动是否启动成功。** 检查 `audio_driver` 终端有没有报连接失败；如果是 STA 模式，确认 `device_ip` 已改成实际 IP。
3. **语音服务是否加载完成。** `sherpa_voice.launch.py` 的模型加载需要时间，没加载完时唤醒通常不会响应。
4. **距离和音量。** 离机器人太远、环境太吵都会影响唤醒，先靠近到 0.5～1 m，用正常音量清晰地说。
5. **是否重复启动。** 同一个音频设备被多个节点占用时，麦克风可能打不开；确认没有重复执行启动命令。

到这里，FishBot 已经能听懂唤醒词、回答问题，具备了最基础的语音交互能力。

下一章，我们给它加上“眼睛”：让它结合摄像头画面回答问题。

---

<a id="ch11"></a>

## 第 11 章 AI 视觉识别

### 11.1 和纯语音对话有什么不同

在开始之前，先简单了解这一章是怎么工作的：

FishBot 会通过摄像头获取当前画面，然后把图像交给**多模态大模型**进行分析。

和前面的纯语音对话不同，这一次大模型不仅能“听懂”你的问题，还能结合摄像头画面一起理解。所以你可以问它“桌子上有什么”“我手里拿的是什么”这类需要“看”的问题。

### 11.2 启动机器人驱动

打开一个新的终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_driver fishbot_driver.launch.py \
  peer_ip:=192.168.4.1
```

这里的 `peer_ip` 同样是机器人 IP。AP 模式为 `192.168.4.1`；STA 模式请改成屏幕显示的实际 IP。

> **说明：** 这个 launch 会同时启动底盘、摄像头和音频驱动，所以本章不需要再单独启动 `audio_driver`，否则可能出现音频设备重复占用。

### 11.3 启动语音服务

打开一个新的终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sherpa_onnx_ros2 sherpa_voice.launch.py
```

同样等待语音模型加载完成。

### 11.4 启动 AI 对话

再打开一个新的终端：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fishbot_ai_dialog ai_dialog.launch.py
```

启动成功后，就可以体验 FishBot 的视觉理解能力了。

### 11.5 开始视觉识别

首先对 FishBot 说：

```text
你好，小鱼
```

听到机器人回答“我在”后，继续说：

```text
帮我看看桌子上有什么
```

FishBot 会结合摄像头画面进行分析，例如回答“桌子上有水杯”。

如果想自己确认摄像头当前拍到了什么，可以打开 RViz 查看相机画面。新开一个终端：

```bash
rviz2
```

在 RViz2 中点击 `Add`，选择 `By topic`，添加 `Image` 显示，并把话题设为 `/image`。如果提示找不到 `rviz2`，先按 [2.5 节](#25-每个新终端都要-source) 加载环境。如果列表里找不到图像话题，先在终端执行 `ros2 topic list | grep image` 确认摄像头是否已经发布数据。

![RViz2 中查看相机画面](images/vision-001.jpg)

对话过程中，之前打开的终端里也能看到大模型的回答内容。

![终端中查看大模型回答](images/vision-002.jpg)

### 11.6 多模态大模型与 YOLO 的区别

需要注意的是，这里的视觉识别使用的是**多模态大模型**，和传统的 YOLO 目标检测并不一样。

因此，它默认返回的是**自然语言描述**，而不是：

- 目标框；
- 类别 ID；
- 置信度。

如果你需要的是“框出目标、给出类别和置信度”，那属于传统目标检测任务，需要另外部署 YOLO 一类的模型；而这一章实现的是“用自然语言描述画面、回答关于画面问题”的能力。两者可以结合，但不要把它们的输出混为一谈。

### 11.7 本章小结

到这里，FishBot 已经可以结合摄像头画面，通过 AI 大模型理解周围环境了。

如果想体验更多能力，可以外接电脑或其他算力板进行扩展。具体怎么做，我们下一章见。

---

<a id="ch12"></a>

## 第 12 章 功能拓展

FishBot V2 支持接入拓展设备，比如笔记本电脑、树莓派、香橙派等。这一章以**笔记本电脑**为例，讲清楚怎么把机器人接到外接算力设备上，并在上面驱动 USB 相机。

> **注意：** 本章需要的系统版本同样是 **Ubuntu 22.04 + ROS 2 Humble**。

### 12.1 为什么需要外接设备

FishBot 自带的核心板负责底盘、雷达、音频等实时性要求高的任务，但算力有限。如果你想在机器人上跑更重的算法（比如自己的视觉模型、SLAM 算法），或者接入性能更强的雷达、摄像头，就可以把一台笔记本或开发板作为“上位机”，通过有线串口控制 FishBot。

这一章要完成的事情：

1. 用 Type-C 线把 FishBot 和笔记本连起来；
2. 把机器人切到 `wifi=off` 的 UART 有线模式；
3. 在笔记本上启动驱动，确认能收到雷达、里程计等数据；
4. 单独接一个 USB 摄像头，用 Python 读取画面；
5. 学会修改串口波特率，以及处理串口权限和占用问题。

### 12.2 准备工作

#### 连接设备

用 Type-C 数据线将 FishBot V2 与笔记本电脑连接。

#### 确认运动学模型

运动学模型需要选择车体对应的类型：

| 底盘 | 运动学模型 |
| --- | --- |
| 二驱差速 | `diff_2wd` |
| 四驱差速 | `diff_4wd` |
| 四驱麦克纳姆轮 | `mecnum` |

如果当前 OLED 显示与车体不同，**单击 `BOOT` 按键**切换。

#### 确认通信方式

使用 `wifi=off`，即有线连接。如果当前 OLED 显示不是 `wifi=off`，**双击 `BOOT` 按键**切换。

#### 确认连接状态

`stat=waiting` 表示当前正在等待连接。插好线并不会立刻变成 connected，**只有上位机启动后**才算连接成功；只插线、不启动上位机，屏幕仍然显示 `waiting`。

#### 确认波特率

`baud=115200` 表示串口波特率为 115200。上位机启动时必须使用同样的波特率，否则通信会不正常。

![OLED 显示 wifi=off、stat=waiting、baud=115200](images/ext-001.jpg)

### 12.3 启动有线连接

打开终端。如果这是第一次在这台电脑上运行，请先确保已经按第 2 章完成编译：

```bash
cd /你的项目地址/fishbot_v2_slam_ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run fishbot_driver base_driver --ros-args -p transport_mode:=serial -p serial_port:=/dev/ttyUSB0 -p serial_baudrate:=115200 -p odom_debug:=1
```

参数含义如下：

- `transport_mode:=serial`：上位机以 serial 串口模式启动；
- `serial_port:=/dev/ttyUSB0`：笔记本电脑识别到的 FishBot V2 串口设备号；
- `serial_baudrate:=115200`：上位机串口波特率。

可选波特率有：`9600`、`19200`、`38400`、`57600`、`115200`、`230400`、`460800`、`921600`。

> **注意：** 必须保证上位机启动时的波特率与 FishBot V2 设置的波特率一致。如果想修改波特率，请参考 [12.8 节](#128-修改波特率)。

上位机启动后，打开一个新的终端，输入：

```bash
ros2 topic list
```

终端显示如下话题，并且雷达开始转动，说明有线连接建立成功。后续控制小车等一系列操作，都与无线连接时一样。

![有线连接成功后的话题列表](images/ext-002.jpg)

### 12.4 为什么摄像头要单独接线

在无线模式下，所有数据都会通过无线通信传输到上位机。

但在有线通信模式下，**串口通信速率不足以支撑视频流**。所以串口传输的数据主要是雷达、IMU、电量、电压、电流、功率、里程计、轮速等；摄像头需要单独走另一条链路。

摄像头的接口是 USB 2.0，需要直接接到笔记本电脑的 USB 接口上，通过代码驱动获取画面。

### 12.5 编写相机驱动代码

创建一个名为 `usb_camera.py` 的 Python 文件，将下面的代码粘贴进去：

```python
import argparse
import sys

import cv2


def parse_device(value: str):
    """Accept either a camera index such as 0 or a path such as /dev/video0."""
    try:
        return int(value)
    except ValueError:
        return value


def parse_args():
    parser = argparse.ArgumentParser(description="Display a USB camera using OpenCV.")
    parser.add_argument(
        "--device",
        type=parse_device,
        default=0,
        help="camera index or device path (default: 0)",
    )
    parser.add_argument("--width", type=int, default=640, help="frame width")
    parser.add_argument("--height", type=int, default=480, help="frame height")
    parser.add_argument("--fps", type=float, default=30.0, help="requested frame rate")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    camera = cv2.VideoCapture(args.device)

    if not camera.isOpened():
        print(
            f"Error: unable to open camera {args.device!r}. "
            "Check the device connection and access permissions.",
            file=sys.stderr,
        )
        return 1

    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    camera.set(cv2.CAP_PROP_FPS, args.fps)

    actual_width = int(camera.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_height = int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = camera.get(cv2.CAP_PROP_FPS)
    print(f"Camera opened: {actual_width}x{actual_height} at {actual_fps:.1f} FPS")
    print("Press q or Esc in the video window to exit.")

    window_name = "USB Camera"
    try:
        while True:
            success, frame = camera.read()
            if not success:
                print("Error: failed to read a frame from the camera.", file=sys.stderr)
                return 2

            cv2.imshow(window_name, frame)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        camera.release()
        cv2.destroyAllWindows()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
```

### 12.6 找到摄像头的设备节点

把 USB 摄像头插到笔记本上，打开一个新的终端。

#### 查看所有摄像头节点

```bash
ls -l /dev/video*
ls -l /dev/v4l/by-id/
```

输出结果类似下图：

![查看摄像头设备节点](images/ext-003.jpg)

#### 检查节点是否支持采集

```bash
udevadm info --query=property --name=/dev/video0
```

使用电脑作为拓展设备时，一般既有电脑自带摄像头，也有外接 USB 摄像头。例如 `/dev/video0` 是外接摄像头，`/dev/video2` 是电脑摄像头。

![检查设备属性](images/ext-004.jpg)

输出里有 `:capture:` 的才是视频采集节点。按这个规则确认当前设备编号，例如确定外接摄像头为 `0`。

#### 查看摄像头支持的分辨率和帧率

先安装工具：

```bash
sudo apt install v4l-utils
```

然后查看：

```bash
v4l2-ctl --device=/dev/video2 --list-formats-ext
```

![查看分辨率和帧率](images/ext-005.jpg)

例如输出中可能显示：分辨率 `1280×720` 支持 `10`、`20` FPS；分辨率 `854×480` 支持 `10`、`25` FPS。实际支持情况以你的摄像头输出为准。

> **注意：** 上面的示例查看的是 `/dev/video2`，下一节运行的却是 `/dev/video0`。这两个编号只是示例，请以你刚才确认的“支持采集”的那个节点为准，不要照抄编号。

### 12.7 运行相机程序

在 `usb_camera.py` 所在目录下打开终端，运行：

```bash
python3 usb_camera.py --device /dev/video0 --width 1280 --height 720 --fps 20
```

参数说明：

- `/dev/video0`：设备节点，请替换成你自己的外接摄像头节点；
- `--width 1280 --height 720 --fps 20`：分辨率和帧率参数。

启动成功后会出现画面，按 `q` 即可关闭窗口。

如果提示 `ModuleNotFoundError: No module named 'cv2'`，说明当前 Python 环境没有安装 OpenCV。先安装再运行：

```bash
sudo apt install -y python3-opencv
```

### 12.8 修改波特率

如果需要修改 FishBot V2 的波特率，可以到 <https://fishros.com/> 进行修改。

> **注意：** 修改配置前，要先把 FishBot V2 设置成 **AP 或 STA 模式**。如果在 `wifi:off` 下修改，会出现乱码。

步骤如下：

**步骤一：连接设备**

![连接设备](images/ext-006.jpg)

**步骤二：修改配置**

![修改配置](images/ext-007.jpg)

**步骤三：向下滑动，找到 serial_baud，修改波特率**

![修改 serial_baud](images/ext-008.jpg)

修改后写入即可。填入的波特率要与上位机的可选波特率一致：`9600`、`19200`、`38400`、`57600`、`115200`、`230400`、`460800`、`921600`。

修改完成后**重启 FishBot V2** 才会生效。上位机启动时，也必须使用与之相同的波特率。

### 12.9 串口权限与占用问题

#### 问题一：串口权限不够

如果启动时报权限错误，可以先临时解决：

```bash
sudo chmod 666 /dev/ttyUSB0
```

> **注意：** 设备拔插后，临时权限可能失效。

更推荐永久解决：

```bash
sudo usermod -aG dialout "$USER"
```

执行后需要**重启系统**才生效。

![串口权限问题](images/ext-009.jpg)

#### 问题二：串口被其他进程占用

如果报错提示 `/dev/ttyUSB0` 已被其他进程占用，驱动无法独占打开串口：

![串口被占用](images/ext-010.jpg)

输入下面的命令查看占用情况：

```bash
sudo fuser -v /dev/ttyUSB0
```

![查看串口占用](images/ext-011.jpg)

常见原因是浏览器里的配置助手还开着，占用了串口。关闭该页面即可。

![关闭配置助手页面](images/ext-012.jpg)

### 12.10 本章小结

这一章我们把 FishBot V2 接到了外接算力设备上，并跑通了 USB 相机。

有了这条有线链路，你就可以在性能更强的设备上跑自己的算法，也可以接入更好的雷达、摄像头等传感器，同时继续通过串口向 FishBot 下发运动控制指令，逐步打造一台属于自己的 ROS 小车。

---

## 写在最后

到这里，这套上手教程就结束了。

回顾一下你完成的事情：装环境、连机器人、遥控、看里程计、建图、导航、自动回充，再到接入大模型做语音和视觉。这些不是孤立的“demo”，而是一台移动机器人最核心的一条链路。你已经把这条链路完整跑通过一遍，这比只看视频、只读代码要扎实得多。

最后给三点建议：

1. **先复现，再理解。** 不要一上来就钻算法细节。先把每个功能稳定跑通，知道“输入是什么、输出是什么、中间经过哪些节点”，再去读源码，会快很多。
2. **报错要留证据。** 把终端报错、`/docking/status`、`ros2 topic list` 的输出保存下来。机器人问题里，一半以上是环境、网络、串口和坐标系不对，不是算法本身。
3. **一次只改一个变量。** 调参数、换地图、改 IP 时，一次只动一处，确认结果后再动下一处。否则出了问题，很难判断是哪一步引入的。

接下来，你可以选一个方向继续深入：SLAM 与导航调参、底盘运动控制、语音交互、视觉模型部署，或者自己设计一个完整的应用场景。把这台小车当成你的实验平台，而不是一个只会按教程跑的玩具。

祝你在机器人这条路上玩得开心。

---

## 附录 A 常见问题

| 现象 | 可能原因 | 去哪里看 |
| --- | --- | --- |
| `ros2: command not found`，或提示找不到 `setup.bash` | ROS 2 未安装，或新终端没有 `source` | [2.1](#21-安装-ubuntu-2204-与-ros-2-humble)、[2.5](#25-每个新终端都要-source) |
| `colcon build` 报找不到依赖包 | 依赖没有安装完整 | [2.4](#24-编译工作空间) |
| 启动驱动后连不上机器人 | IP 不对、通信模式不对、电脑没连上机器人热点 | [3.1](#31-ap-路由模式推荐新手使用) |
| 虚拟机里看不到 Wi-Fi 选项 | USB 无线网卡没有直通给虚拟机 | [3.1](#31-ap-路由模式推荐新手使用) |
| STA 模式连不上 Wi-Fi | Wi-Fi 是 5 GHz，或密码错误 | [3.2](#32-sta-设备模式) |
| 雷达不转，终端没有数据 | 驱动没启动、串口不对、供电异常 | [4.1](#41-启动底盘和激光雷达) |
| RViz2 里看不到里程计箭头 | `Fixed Frame` 不是 `odom`，或 QoS 不是 `Best Effort` | [4.4](#44-用-rviz2-可视化里程计) |
| 建出的地图有明显重影、错位 | 移动太快、直接搬动机器人、玻璃反射、里程计误差 | [6.5](#65-开始建图) |
| 导航时机器人不动或定位漂移 | 初始位姿不准、地图与现场不一致 | [7.4](#74-设置机器人初始位置) |
| 自动回充中途失败 | 地图/定位不准、桩前点失效、通道有障碍 | [8.6](#86-查看回充状态) |
| 语音唤醒没有反应 | API Key 未生效、音频驱动没起来、模型未加载完 | [10.6](#106-常见问题与小结) |
| 视觉回答和画面不符 | 摄像头没对准、画面太暗、网络延迟 | [11.5](#115-开始视觉识别) |
| `Permission denied: /dev/ttyUSB0` | 当前用户没有串口权限 | [12.9](#129-串口权限与占用问题) |
| `Device or resource busy: /dev/ttyUSB0` | 串口被浏览器配置助手或其他进程占用 | [12.9](#129-串口权限与占用问题) |
| `ModuleNotFoundError: No module named 'cv2'` | Python 环境缺少 OpenCV | [12.7](#127-运行相机程序) |

> **排查原则：** 先看终端第一条报错，不要只看最后一行；先确认“环境/网络/串口”这些底层条件，再怀疑算法。

---

## 附录 B 命令速查

下面只列**单行命令**，多行 launch 命令请到对应小节复制，避免格式变化导致参数丢失。

### 环境与编译

| 目的 | 命令 | 小节 |
| --- | --- | --- |
| 安装 ROS 2 | `wget http://fishros.com/install -O fishros && . fishros` | [2.1](#21-安装-ubuntu-2204-与-ros-2-humble) |
| 编译工作空间 | `colcon build` | [2.4](#24-编译工作空间) |
| 加载 ROS 2 | `source /opt/ros/humble/setup.bash` | [2.5](#25-每个新终端都要-source) |
| 加载工作空间 | `source install/setup.bash` | [2.5](#25-每个新终端都要-source) |

### 底盘、雷达与遥控

| 目的 | 命令 | 小节 |
| --- | --- | --- |
| 键盘遥控 | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` | [4.2](#42-键盘控制) |
| 查看里程计位姿 | `ros2 topic echo /odom --field pose.pose` | [4.3](#43-查看里程计信息) |
| 打开 RViz2 | `rviz2` | [4.4](#44-用-rviz2-可视化里程计) |
| 查看雷达频率 | `ros2 topic hz /scan` | [6.2](#62-检查雷达和里程计) |
| 查看里程计频率 | `ros2 topic hz /odom` | [6.2](#62-检查雷达和里程计) |
| 查看所有话题 | `ros2 topic list` | [12.3](#123-启动有线连接) |

### 建图、导航与回充

| 目的 | 命令 | 小节 |
| --- | --- | --- |
| 保存地图 | `ros2 run nav2_map_server map_saver_cli -f "$PWD/src/fishbot_nav2/maps/fishbot_map"` | [6.6](#66-保存地图) |
| 查看回充状态 | `ros2 topic echo /docking/status` | [8.6](#86-查看回充状态) |
| 发起自动回充 | `ros2 service call /docking/start std_srvs/srv/Trigger {}` | [8.7](#87-发起自动回充) |

### 串口与相机

| 目的 | 命令 | 小节 |
| --- | --- | --- |
| 临时串口权限 | `sudo chmod 666 /dev/ttyUSB0` | [12.9](#129-串口权限与占用问题) |
| 永久串口权限 | `sudo usermod -aG dialout "$USER"` | [12.9](#129-串口权限与占用问题) |
| 查看串口占用 | `sudo fuser -v /dev/ttyUSB0` | [12.9](#129-串口权限与占用问题) |
| 查看摄像头节点 | `ls -l /dev/video*` | [12.6](#126-找到摄像头的设备节点) |
| 安装 v4l 工具 | `sudo apt install v4l-utils` | [12.6](#126-找到摄像头的设备节点) |

---

## 附录 C 术语表

| 术语 | 含义 |
| --- | --- |
| **ROS 2** | 机器人操作系统 2，提供节点通信、工具链和软件包生态 |
| **节点（Node）** | 一个独立运行的 ROS 2 程序，比如雷达驱动、导航、语音服务 |
| **话题（Topic）** | 节点之间持续发布/订阅数据的通道，例如 `/scan`、`/odom` |
| **服务（Service）** | 一次请求对应一次响应的通信方式，例如 `/docking/start` |
| **launch 文件** | 用一条命令启动多个节点和参数的 Python 脚本 |
| **工作空间（Workspace）** | 存放源码、编译产物和安装目录的文件夹，本项目是 `fishbot_v2_slam_ros2` |
| **colcon** | ROS 2 的编译工具 |
| **source** | 把 ROS 2 或工作空间的环境变量加载到当前终端 |
| **里程计（Odometry）** | 根据轮子编码器等推算出的机器人位姿变化，话题 `/odom` |
| **TF** | ROS 2 中管理坐标变换的系统，描述雷达、底盘、地图之间的相对位置 |
| **SLAM** | 同时定位与建图，机器人边移动边构建地图 |
| **Nav2** | ROS 2 的导航框架，负责全局规划、局部控制和恢复行为 |
| **AMCL** | 基于粒子滤波的二维定位算法，Nav2 中用于在地图上定位 |
| **代价地图（Costmap）** | 导航时把障碍物、膨胀区转换成“通行代价”的栅格地图 |
| **QoS** | 话题通信的服务质量配置，例如 `Reliable`、`Best Effort` |
| **多模态大模型** | 能同时处理文字和图像的模型，例如 `qwen3-vl-plus` |
| **ASR / TTS** | 语音识别 / 语音合成 |
| **上位机** | 通过 Wi-Fi 或串口控制机器人的电脑或开发板 |
| **波特率（Baudrate）** | 串口通信速率，本项目默认 `115200` |
| **AP / STA / UART** | 机器人开热点 / 机器人连现有 Wi-Fi / 串口有线通信 |
