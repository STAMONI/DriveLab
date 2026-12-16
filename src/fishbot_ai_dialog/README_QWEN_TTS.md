# Qwen TTS 节点 - 改进版（AudioFrame 输出）

## 概述

改进版的 Qwen TTS 节点参考了 Sherpa TTS 节点的设计，采用 **AudioFrame 消息** 而非本地播放，实现了：

- ✅ 远程合成（使用千问 TTS API）
- ✅ 分块发送（避免阻塞）
- ✅ 灵活的音频处理（音量、前置/后置静音）
- ✅ 标准 ROS2 集成（AudioFrame 格式）

## 架构流程

```
文本输入 → Qwen TTS API → WAV 文件下载
    ↓
WAV 解析 → 音量调整 → PCM16 编码
    ↓
分块处理（chunk_ms）→ 添加静音
    ↓
发送 AudioFrame 到 /audio/spk topic
```

## 使用方法

### 1. 环境配置

```bash
# 设置 API Key
export DASHSCOPE_API_KEY="your-api-key"
```

### 2. 构建

```bash
cd ~/fishbot_v2/fishbot_v2_slam_ros2
source /opt/ros/humble/setup.bash
colcon build --packages-select fishbot_ai_dialog
```

### 3. 运行

```bash
# 启动完整系统（LLM + TTS）
ros2 launch fishbot_ai_dialog ai_dialog.launch.py

# 或单独启动 TTS 节点
ros2 run fishbot_ai_dialog ai_tts_node
```

### 4. 测试

```bash
# 终端 1: 启动节点
ros2 launch fishbot_ai_dialog ai_dialog.launch.py

# 终端 2: 发送测试消息
ros2 topic pub /speech/tts/input std_msgs/msg/String "data: 你好，我是小鱼机器人！"

# 终端 3: 监听输出
ros2 topic echo /audio/spk
```

## 配置参数（ai_tts.yaml）

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `input_topic` | `/speech/tts/input` | 输入文本话题 |
| `output_topic` | `/audio/spk` | 输出音频话题 |
| `tts_voice` | `Chelsie` | 音色 (Cherry/Serena/Ethan/Chelsie) |
| `api_key` | 空（从环境变量读取） | DashScope API Key |
| `volume_gain` | `1.0` | 音量增益 (推荐 0.5-2.0) |
| `chunk_ms` | `64` | 分块大小（毫秒） |
| `pre_speech_silence_ms` | `300` | 前置静音（毫秒） |
| `post_speech_silence_ms` | `300` | 后置静音（毫秒） |

## 支持的音色

| 音色 | 性别 | 特点 |
|------|------|------|
| `Cherry` | 女性 | 自然流畅 |
| `Serena` | 女性 | 柔和友好 |
| `Chelsie` | 女性 | 清晰明亮 |
| `Ethan` | 男性 | 低沉稳重 |

## 消息格式

### 输入 (String)
```
话题: /speech/tts/input
数据: "你好，我是小鱼机器人"
```

### 输出 (AudioFrame)
```
话题: /audio/spk
消息类型: fishbot_msgs/AudioFrame
属性:
  - header.frame_id: "speech_tts"
  - sample_rate: 22050 或 24000
  - channels: 1 (单声道)
  - encoding: "S16_LE" (16位有符号小端)
  - data: 音频采样数据列表
```

## 故障排查

### 1. "API key not configured"
```bash
# 检查环境变量
echo $DASHSCOPE_API_KEY

# 重新设置
export DASHSCOPE_API_KEY="your-api-key"
```

### 2. "TTS API error"
- 检查 API Key 是否有效
- 检查网络连接
- 查看日志：`ros2 topic echo /rosout` 

### 3. 没有接收到 AudioFrame
- 确保节点已启动：`ros2 node list`
- 检查话题：`ros2 topic list`
- 查看话题内容：`ros2 topic echo /audio/spk`

## 与 Sherpa TTS 对比

| 特性 | Sherpa | Qwen (改进版) |
|------|--------|--------------|
| 合成方式 | 本地 ONNX 模型 | 远程 API |
| 速度 | 快（本地） | 中等（依赖网络） |
| 依赖 | sherpa-onnx | dashscope |
| 输出格式 | AudioFrame | AudioFrame ✓ |
| 分块发送 | 支持 | 支持 ✓ |
| 前置/后置静音 | 支持 | 支持 ✓ |
| 多语言 | 有限 | 仅中文 |
| 成本 | 无（本地） | 按调用计费 |

## 开发说明

### 添加新的音色

修改 `ai_tts.yaml`：
```yaml
tts_voice: "Cherry"  # 更改为其他支持的音色
```

### 调整音量

修改 `ai_tts.yaml`：
```yaml
volume_gain: 1.5  # 提升音量 50%
```

### 修改分块大小

```yaml
chunk_ms: 128  # 更大的分块（更低的延迟但更少的消息）
```

## 相关文件

- [ai_tts_node.py](../fishbot_ai_dialog/ai_tts_node.py) - 主节点实现
- [ai_tts.yaml](../config/ai_tts.yaml) - 参数配置
- [ai_dialog.launch.py](../launch/ai_dialog.launch.py) - 启动文件
- [llm_dialog_node.py](../fishbot_ai_dialog/llm_dialog_node.py) - LLM 节点（配套）
