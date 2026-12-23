#!/usr/bin/env bash
# DriveCore 科技展一键启动 / 健康自检 / 故障恢复脚本
#
# 用法：
#   ./start_exhibition.sh              # 一键检查并拉起全部服务（已运行的自动跳过）
#   ./start_exhibition.sh --demo       # 拉起全部服务并开启三机模拟演示
#   ./start_exhibition.sh status       # 仅查看各服务实时健康状态
#   ./start_exhibition.sh restart-cam  # 仅秒级重启 3D 俯视相机与三机同步（不重载 CARLA）
set -euo pipefail

ROOT="/home/wjn/apollo-local"
EDU_DIR="${ROOT}/sim_edu_platform"
CARLA_PY="${ROOT}/.venv_carla10/bin/python"
CMD="${1:-start}"
AUTO_DEMO=0
for arg in "$@"; do
  if [ "$arg" = "--demo" ]; then AUTO_DEMO=1; fi
done

lan_ip() {
  hostname -I 2>/dev/null | awk '{print $1}' || echo "127.0.0.1"
}

check_web() {
  curl -fsS --max-time 2 http://127.0.0.1:8099/api/real_cars >/dev/null 2>&1
}

check_cam() {
  curl -fsS --max-time 2 http://127.0.0.1:18085/healthz 2>/dev/null | grep -q '"ok": true'
}

check_carla_yifu() {
  curl -fsS --max-time 3 http://127.0.0.1:8099/api/status 2>/dev/null | python3 -c '
import json, sys
try:
    d = json.load(sys.stdin)
    rt = d.get("runtime") or {}
    m = ((rt.get("map") or {}).get("name") or "").lower()
    ok = (rt.get("mode") in ("carla_direct", "carla_fused")) and ("yifu" in m)
    sys.exit(0 if ok else 1)
except Exception:
    sys.exit(1)
'
}

print_status() {
  local ip
  ip="$(lan_ip)"
  echo "============================================================"
  echo " DriveCore · 逸夫楼科技展系统健康自检"
  echo "============================================================"
  if check_web; then
    echo "  [OK]   Web 控制台 (:8099)     -> http://${ip}:8099"
  else
    echo "  [FAIL] Web 控制台 (:8099)     -> 未运行"
  fi
  if check_carla_yifu; then
    echo "  [OK]   CARLA 桥接 (逸夫楼)    -> 在线"
  else
    echo "  [WARN] CARLA 桥接 (逸夫楼)    -> 未就绪或非逸夫楼地图"
  fi
  if check_cam; then
    local age
    age=$(curl -fsS --max-time 2 http://127.0.0.1:18085/healthz 2>/dev/null | python3 -c 'import json,sys; print(json.load(sys.stdin).get("age_s","-"))')
    echo "  [OK]   3D 俯视相机 (:18085)   -> 在线 (frame age=${age}s)"
  else
    echo "  [FAIL] 3D 俯视相机 (:18085)   -> 未运行"
  fi
  if check_web; then
    curl -fsS --max-time 2 http://127.0.0.1:8099/api/real_cars 2>/dev/null | python3 -c '
import json, sys
d = json.load(sys.stdin)
cars = [c["name"] + "(" + str(c.get("state", "")) + ")" for c in d.get("cars", []) if c.get("online")]
cnt = d.get("online_count", 0)
print(f"  [INFO] 在线设备 ({cnt} 台)        ->", ", ".join(cars) if cars else "无（可在网页点「开启模拟演示」或接入实车）")
'
  fi
  echo "============================================================"
}

if [ "$CMD" = "status" ]; then
  print_status
  exit 0
fi

if [ "$CMD" = "restart-cam" ]; then
  echo "[exhibition] 正在重启 3D 俯视相机与三机同步..."
  pkill -f "[c]arla_fleet_sync.py" || true
  sleep 0.5
  nohup "${CARLA_PY}" "${EDU_DIR}/yifu_map/carla_fleet_sync.py" >/tmp/carla_fleet_sync.log 2>&1 &
  sleep 2.5
  print_status
  exit 0
fi

# 1. 确保 :8099 网页服务在线
if ! check_web; then
  echo "[1/3] 启动 DriveCore Web 控制台 (:8099)..."
  nohup python3 "${EDU_DIR}/server.py" --port 8099 >/tmp/drivecore_8099.log 2>&1 &
  for _ in $(seq 1 15); do
    if check_web; then break; fi
    sleep 0.4
  done
else
  echo "[1/3] DriveCore Web 控制台 (:8099) 已在运行，跳过。"
fi

# 2. 确保 CARLA 1.0 + 逸夫楼地图桥接在线
if ! check_carla_yifu; then
  echo "[2/3] 正在拉起 CARLA 1.0 + 逸夫楼地图桥接（约 1~2 分钟）..."
  bash "${EDU_DIR}/yifu_map/switch_map.sh" yifu
else
  echo "[2/3] CARLA 1.0 + 逸夫楼地图桥接已在线，跳过重载。"
fi

# 3. 确保 3D 俯视相机与三机同步在线
if ! check_cam; then
  echo "[3/3] 启动 CARLA 3D 三机同步与高空俯视相机 (:18085)..."
  pkill -f "[c]arla_fleet_sync.py" || true
  sleep 0.4
  nohup "${CARLA_PY}" "${EDU_DIR}/yifu_map/carla_fleet_sync.py" >/tmp/carla_fleet_sync.log 2>&1 &
  for _ in $(seq 1 15); do
    if check_cam; then break; fi
    sleep 0.5
  done
else
  echo "[3/3] CARLA 3D 俯视相机 (:18085) 已在运行，跳过。"
fi

# 可选：自动开启三机演示
if [ "$AUTO_DEMO" = "1" ]; then
  curl -fsS -X POST -H "Content-Type: application/json" -d '{"enable":true}' http://127.0.0.1:8099/api/real_cars/demo >/dev/null || true
fi

print_status
