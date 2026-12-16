#!/usr/bin/env bash
# 把导航地图（默认 maps/fishbot_map.yaml = SLAM 挡板 + CAD 车道的融合图，也支持任意 PGM+YAML）
# 通过 Nav2 的 MapServer 接口直接下发给小车。
#
# 原理：起一个只含 map_server + lifecycle_manager 的小栈，它会把 /map 以
# transient_local QoS 发布出去；小车上的 Nav2（StaticLayer / map_server /
# AMCL）订阅 /map 后立刻用上这张图。不需要往车上拷贝任何文件，也不需要
# 小车有 SSH。前提：PC 和小车在同一 DDS 域，即 ROS_DOMAIN_ID / RMW 一致
# （fishbot 默认走 192.168.4.x 这条 USB 网卡，默认 domain 0）。
#
# 用法：
#   ./send_map_to_car.sh                              # 下发默认融合地图
#   ./send_map_to_car.sh /path/to/foo.yaml            # 下发指定地图
#   ./send_map_to_car.sh foo.yaml --hold 30           # 持续发布 30 秒
#
# 参数：
#   --hold <秒>   多久后退出，默认 60；期间保持 /map 存活供车上重新订阅
#   --domain <N>  临时指定 ROS_DOMAIN_ID
#   --check       只检查环境与小车可见性，不下发
set -o pipefail   # 注意：不能用 set -u，ROS 的 setup.bash 引用了未定义变量

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"             # 工作空间根目录（含 src/ install/）
DEFAULT_MAP="$WS_DIR/src/fishbot_nav2/maps/fishbot_map.yaml"

MAP_FILE="$DEFAULT_MAP"
HOLD=60
CHECK_ONLY=0

while [ $# -gt 0 ]; do
    case "$1" in
        --hold)   HOLD="$2"; shift 2 ;;
        --domain) export ROS_DOMAIN_ID="$2"; shift 2 ;;
        --check)  CHECK_ONLY=1; shift ;;
        -h|--help) sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)        MAP_FILE="$1"; shift ;;
    esac
done

# ---------- 环境 ----------
if [ -z "${ROS_DISTRO:-}" ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [ -f "$WS_DIR/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$WS_DIR/install/setup.bash"
fi

# 沙箱 / 只读 HOME 下 ~/.ros 可能不可写
if ! touch "${HOME:-/nonexistent}/.ros/.write_test" 2>/dev/null; then
    export ROS_HOME=/tmp/ros_home
    mkdir -p "$ROS_HOME"
fi
rm -f "${HOME:-/nonexistent}/.ros/.write_test" 2>/dev/null

ok()   { printf '  \033[32m✓\033[0m %s\n' "$*"; }
err()  { printf '  \033[31m✗\033[0m %s\n' "$*"; }
info() { printf '  \033[36m·\033[0m %s\n' "$*"; }

echo "== 1/4 检查地图文件 =="
if [ ! -f "$MAP_FILE" ]; then
    err "地图文件不存在: $MAP_FILE"; exit 1
fi
MAP_DIR="$(cd "$(dirname "$MAP_FILE")" && pwd)"
MAP_NAME="$(basename "$MAP_FILE")"
IMG_REL="$(awk -F': *' '/^ *image:/{print $2; exit}' "$MAP_FILE" | tr -d '"'"'"' \r')"
IMG_REL="${IMG_REL:-${MAP_NAME%.yaml}.pgm}"
case "$IMG_REL" in
    /*) IMG_PATH="$IMG_REL" ;;
    *)  IMG_PATH="$MAP_DIR/$IMG_REL" ;;
esac
ok "yaml: $MAP_FILE"
if [ ! -f "$IMG_PATH" ]; then
    err "yaml 引用的图像不存在: $IMG_PATH"; exit 1
fi
if head -c 2 "$IMG_PATH" | grep -qE "^P[2-6]"; then
    PGM_HDR="$(head -c 64 "$IMG_PATH" | tr '\n' ' ')"
    ok "pgm : $IMG_PATH"
    info "头信息: $PGM_HDR"
else
    err "图像不是 PGM: $IMG_PATH"; exit 1
fi
for key in resolution origin occupied_thresh free_thresh mode; do
    v="$(awk -F': *' -v k="^ *$key:" '$0 ~ k {print $2; exit}' "$MAP_FILE")"
    info "$key: ${v:-<未写，用 Nav2 默认>}"
done

echo "== 2/4 检查 ROS 环境 =="
ok "ROS_DISTRO=${ROS_DISTRO:-<空>}"
info "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0（默认）}  RMW=${RMW_IMPLEMENTATION:-默认}"
if ! command -v ros2 >/dev/null; then err "找不到 ros2 命令"; exit 1; fi

echo "== 3/4 检查与小车的连通 =="
CAR_IP=""
for ip in 192.168.4.1; do
    if timeout 2 ping -c1 -W1 "$ip" >/dev/null 2>&1; then CAR_IP="$ip"; fi
done
if [ -n "$CAR_IP" ]; then
    ok "小车 $CAR_IP 可达"
    LAN_IP="$(ip -4 route get "$CAR_IP" 2>/dev/null | sed -n 's/.*src \([0-9.]*\).*/\1/p')"
    info "本机经 $LAN_IP 访问小车（同网段，DDS 组播可用）"
else
    err "ping 不通 192.168.4.1，确认已连上小车的 USB/WiFi 热点（本机应为 192.168.4.x）"
    ip -4 addr show 2>/dev/null | grep -E "inet 192\.168\.4\." || info "没有 192.168.4.x 的网卡"
fi
CAR_NODES="$(timeout 5 ros2 node list 2>/dev/null || true)"
if [ -n "$CAR_NODES" ]; then
    ok "DDS 可见的节点:"
    echo "$CAR_NODES" | sed 's/^/      /'
    echo "$CAR_NODES" | grep -qiE "map_server|nav2|amcl" \
        && ok "小车已有 Nav2 在运行，下发后会被 StaticLayer/AMCL 采用" \
        || info "小车当前没有 map_server/nav2 节点，先在小车上启动导航再下发"
else
    info "当前图形里看不到任何 ros2 节点（小车侧 ROS 未启动，或 ROS_DOMAIN_ID/RMW 不一致）"
fi
if [ "$CHECK_ONLY" = "1" ]; then echo "== 仅检查，结束 =="; exit 0; fi

echo "== 4/4 发布地图到 /map（保持 ${HOLD}s；Ctrl-C 提前结束）=="
info "在车上观察：ros2 topic echo /map --once --field info"
info "在 PC 上验证：ros2 run nav2_map_server map_saver_cli -f /tmp/map_check"

LAUNCH_FILE="$(mktemp /tmp/send_map_XXXXXX.launch.py)"
cleanup() { rm -f "$LAUNCH_FILE"; }
trap cleanup EXIT INT TERM
cat > "$LAUNCH_FILE" <<PYEOF
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    return LaunchDescription([
        LifecycleNode(
            package='nav2_map_server',
            executable='map_server',
            name='car_map_publisher',
            namespace='',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'yaml_filename': '$MAP_FILE',
                'topic_name': 'map',
            }]),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='car_map_lifecycle',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': ['car_map_publisher'],
            }]),
    ])
PYEOF

set +e
timeout --signal=INT "$HOLD" ros2 launch "$LAUNCH_FILE"
RC=$?
set -e
[ "$RC" = "124" ] && ok "已持续发布 ${HOLD}s 后退出"
echo "== 完成：若车上导航已运行，地图应立即生效；没有变化就确认 ROS_DOMAIN_ID 后重试 =="