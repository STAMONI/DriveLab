#!/bin/bash

# FishBot AI 对话系统快速启动脚本

set -e

echo "=========================================="
echo "FishBot AI 对话系统启动"
echo "=========================================="

# 检查环境变量
if [ -z "$DASHSCOPE_API_KEY" ]; then
    echo "❌ 错误: 未设置 DASHSCOPE_API_KEY 环境变量"
    echo ""
    echo "请先设置 API Key:"
    echo "  export DASHSCOPE_API_KEY='your-api-key'"
    exit 1
fi

echo "✓ API Key 已配置: ${DASHSCOPE_API_KEY:0:20}..."

# 获取脚本所在目录
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
WORKSPACE_DIR=$(dirname $(dirname $(dirname "$SCRIPT_DIR")))

echo "✓ 工作空间: $WORKSPACE_DIR"

# 进入工作空间
cd "$WORKSPACE_DIR"

# 设置环境
echo "✓ 设置 ROS2 环境..."
source /opt/ros/humble/setup.bash
source install/setup.bash

# 构建（可选）
if [ "$1" == "--build" ] || [ "$1" == "-b" ]; then
    echo "🔨 正在构建..."
    colcon build --packages-select fishbot_ai_dialog
fi

# 启动模式
case "$1" in
    "")
        # 默认启动完整系统
        echo ""
        echo "=========================================="
        echo "启动完整系统 (LLM + TTS)"
        echo "=========================================="
        echo ""
        echo "ROS 节点:"
        echo "  - llm_dialog_node: 千问 LLM 对话"
        echo "  - ai_tts_node: 千问 TTS 语音合成"
        echo ""
        echo "话题:"
        echo "  输入: /speech/tts/input (String)"
        echo "  输出: /audio/spk (AudioFrame)"
        echo ""
        ros2 launch fishbot_ai_dialog ai_dialog.launch.py
        ;;
    
    "llm")
        # 仅启动 LLM 节点
        echo ""
        echo "=========================================="
        echo "启动仅 LLM 节点"
        echo "=========================================="
        ros2 run fishbot_ai_dialog llm_dialog_node
        ;;
    
    "tts")
        # 仅启动 TTS 节点
        echo ""
        echo "=========================================="
        echo "启动仅 TTS 节点"
        echo "=========================================="
        ros2 run fishbot_ai_dialog ai_tts_node
        ;;
    
    "test")
        # 测试模式
        echo ""
        echo "=========================================="
        echo "启动测试"
        echo "=========================================="
        echo ""
        echo "启动 TTS 节点并监听输出..."
        echo ""
        
        # 后台启动节点
        ros2 run fishbot_ai_dialog ai_tts_node &
        TTS_PID=$!
        
        sleep 2
        
        echo "发送测试消息..."
        ros2 topic pub -1 /speech/tts/input std_msgs/msg/String "data: 你好，我是小鱼机器人，很高兴为你服务！"
        
        echo ""
        echo "监听音频输出（Ctrl+C 停止）..."
        ros2 topic echo /audio/spk
        
        # 清理
        kill $TTS_PID 2>/dev/null || true
        ;;
    
    "help" | "-h" | "--help")
        echo ""
        echo "使用方法: $0 [命令]"
        echo ""
        echo "命令:"
        echo "  (无)     默认启动完整系统"
        echo "  llm      仅启动 LLM 节点"
        echo "  tts      仅启动 TTS 节点"
        echo "  test     运行快速测试"
        echo "  -b,--build  构建后启动"
        echo "  help     显示此帮助信息"
        echo ""
        echo "示例:"
        echo "  # 启动完整系统"
        echo "  $0"
        echo ""
        echo "  # 构建后启动"
        echo "  $0 --build"
        echo ""
        echo "  # 仅启动 TTS"
        echo "  $0 tts"
        echo ""
        ;;
    
    *)
        echo "❌ 未知命令: $1"
        echo "使用 '$0 help' 查看帮助"
        exit 1
        ;;
esac
