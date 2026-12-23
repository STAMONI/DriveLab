#!/usr/bin/env bash
# 一键加载本工作空间的 ROS 2 环境。
#   source ~/project/fishbot_v2_slam_ros2/setup_env.sh
# 必须在当前 shell 里 source（不要 ./ 执行），否则对环境无效。
# 用 return 而不是 exit，免得误用 ./ 执行时把终端关掉。
if [ -n "${ROS_DISTRO:-}" ] && [ -f /opt/ros/humble/setup.bash ]; then
    :  # 已加载过 ROS
elif [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    . /opt/ros/humble/setup.bash
else
    echo "找不到 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble" >&2
    return 1 2>/dev/null || exit 1
fi

_WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -f "$_WS_DIR/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    . "$_WS_DIR/install/setup.bash"
else
    echo "还没有编译：先在 $_WS_DIR 执行 ./build.sh" >&2
    unset _WS_DIR
    return 1 2>/dev/null || exit 1
fi
unset _WS_DIR

# Wayland 下强制 Qt 走 XWayland，避免 rviz2 闪屏与点击坐标偏移
if [ "${XDG_SESSION_TYPE:-}" = "wayland" ] && [ -z "${QT_QPA_PLATFORM:-}" ]; then
    export QT_QPA_PLATFORM=xcb
fi

echo "ROS 环境已加载: ${ROS_DISTRO} + $(dirname "$(dirname "$(command -v ros2)")")/../.."
echo "  ros2 pkg prefix fishbot_nav2 -> $(ros2 pkg prefix fishbot_nav2 2>/dev/null || echo '<未找到>')"
