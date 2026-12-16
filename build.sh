#!/usr/bin/env bash
# 构建脚本：自动加载 ROS 2 Humble（以及本机的 conda ros 环境），然后调用 colcon。
# 用法：./build.sh [colcon build 的额外参数]
set -e

cd "$(dirname "$0")"

if [ -z "${ROS_DISTRO:-}" ]; then
    if [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]; then
        # shellcheck disable=SC1091
        source "$HOME/miniconda3/etc/profile.d/conda.sh"
        if ! conda activate ros 2>/dev/null; then
            echo "警告：无法激活 conda 环境 ros，将使用系统 Python 继续。" >&2
        fi
    fi
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi

colcon build --symlink-install "$@"
