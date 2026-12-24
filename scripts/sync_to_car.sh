#!/usr/bin/env bash
# 通过网线将本工作站的 DriveLab-roscar 同步到车载便携电脑，并自动构建与安装 roscar-show。
#
# 用法：
#   ./scripts/sync_to_car.sh <对方用户名>@<对方IP或fe80地址> [--build]
# 示例：
#   ./scripts/sync_to_car.sh fishbot@192.168.10.2 --build
#   ./scripts/sync_to_car.sh fishbot@[fe80::e083:4900:1736:4102%enp5s0] --build

set -euo pipefail

if [ $# -lt 1 ]; then
    echo "用法: $0 <user@host> [--build]"
    exit 1
fi

TARGET="$1"
DO_BUILD=0
if [ "${2:-}" = "--build" ]; then
    DO_BUILD=1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
REMOTE_DIR="~/DriveLab-roscar"

echo "=== 1/3 同步项目文件到 $TARGET:$REMOTE_DIR ==="
rsync -avz --delete \
    --exclude 'build/' \
    --exclude 'install/' \
    --exclude 'log/' \
    --exclude '__pycache__/' \
    --exclude '.git/' \
    "$WS_DIR/" "$TARGET:$REMOTE_DIR/"

echo "=== 2/3 在车载电脑安装 roscar-show 与 stop 命令 ==="
ssh "$TARGET" "bash -lc 'cd $REMOTE_DIR && chmod +x build.sh scripts/roscar-show scripts/stop && ./scripts/roscar-show install'"

if [ "$DO_BUILD" -eq 1 ]; then
    echo "=== 3/3 在车载电脑编译 ROS 2 工作空间 ==="
    ssh "$TARGET" "bash -lc 'cd $REMOTE_DIR && source /opt/ros/humble/setup.bash && colcon build --symlink-install'"
else
    echo "=== 3/3 跳过编译（如改了 src/ 请加 --build）==="
fi

echo "同步完成！现在可在车载电脑终端直接运行：roscar-show start"
