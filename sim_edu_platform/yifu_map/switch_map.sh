#!/usr/bin/env bash
# Switch DriveCore Teaching Platform (:8099) CARLA 1.0 map cleanly between:
#   yifu     -> Yifu Hall 15x Arena (100% connected, J=7.5m, 3D bridge + 4 live traffic lights)
#   town10hd -> Default urban city map (Town10HD_Opt + carla_town10hd)
set -euo pipefail

MODE="${1:-yifu}"
ROOT="/home/wjn/apollo-local"
YIFU_DIR="${ROOT}/sim_edu_platform/yifu_map"
BIN="${ROOT}/carla_bridge/bin"

if [ "${MODE}" = "yifu" ]; then
  echo "[switch_map] Loading Yifu Hall Arena 15x (with 4 live traffic lights) into CARLA 1.0 + DriveCore..."
  docker exec apollo-local bash -lc 'rm -rf /apollo/modules/map/data/carla_yifu_track_10x && cp -a /apollo_workspace/modules/map/data/carla_yifu_track_10x /apollo/modules/map/data/carla_yifu_track_10x && [ -f /apollo/modules/map/data/carla_yifu_track_10x/sim_map.bin ] || cp /apollo/modules/map/data/carla_yifu_track_10x/base_map.bin /apollo/modules/map/data/carla_yifu_track_10x/sim_map.bin'
  CARLA_VERSION=1.0 \
  CARLA_MAP_NAME="carla_yifu_track_10x" \
  TOWN="" \
  RELAY_ARGS="--republish-planning-lane --map-bin /apollo/modules/map/data/carla_yifu_track_10x/base_map.bin --traffic-light-map /apollo/modules/map/data/carla_yifu_track_10x/base_map.txt" \
    "${BIN}/up.sh" \
    --opendrive "${YIFU_DIR}/yifu_track_10x_carla.xodr" \
    --spawn-x 20.0 --spawn-y -4.2 --spawn-yaw 0 \
    --blueprint vehicle.kia.niro --hqev --manual-gear --dt 0.02 --rolling-start 0 \
    --camera-stream --camera-port 18082 --camera-width 1280 --camera-height 720 --camera-fps 30 --camera-jpeg-quality 78 --camera-view front \
    --sensors gnss,imu,lidar,camera,radar
  "${ROOT}/.venv_carla10/bin/python" "${YIFU_DIR}/spawn_yifu_props.py" || true
  pkill -f "[c]arla_fleet_sync.py" || true
  nohup "${ROOT}/.venv_carla10/bin/python" "${YIFU_DIR}/carla_fleet_sync.py" >/tmp/carla_fleet_sync.log 2>&1 &
  "${BIN}/fake_pred.sh" start || true
  docker exec apollo-local bash -lc 'sed -i "s|^--map_dir=.*|--map_dir=/apollo/modules/map/data/carla_yifu_track_10x|" /apollo/modules/common/data/global_flagfile.txt; pkill -f "[r]outing.dag|[p]lanning.dag|[y]ifu_traffic_lights.py" || true'
  sleep 1
  docker exec -d -e CARLA_CYBER_ROOT=/opt/carla_bridge/cyber_runtime -e CYBER_CONF_PATH=/opt/carla_bridge/cyber_runtime/conf apollo-local bash -lc 'source /opt/apollo/neo/setup.sh >/dev/null 2>&1; export CYBER_PATH=/opt/carla_bridge/cyber_runtime; cd /apollo_workspace; nohup mainboard -d /apollo/modules/routing/dag/routing.dag >/apollo_workspace/data/log/routing_yifu.log 2>&1 & nohup mainboard -d /apollo/modules/planning/planning_component/dag/planning.dag -d /apollo/modules/external_command/process_component/dag/external_command_process.dag >/apollo_workspace/data/log/planning_yifu.log 2>&1 &'
  sleep 4
  echo "[switch_map] Sending demo route on Yifu Hall 15x (20.0, 4.2) -> (65.0, 61.8)..."
  curl -fsS -X POST http://127.0.0.1:8099/api/route \
    -H 'Content-Type: application/json' \
    -d '{"x0": 20.0, "y0": 4.2, "x1": 65.0, "y1": 61.8}' || true
  echo ""
  echo "[switch_map] Yifu Hall Arena 15x is LIVE!"
elif [ "${MODE}" = "town10hd" ]; then
  echo "[switch_map] Switching back to Town10HD_Urban..."
  docker exec apollo-local bash -lc 'pkill -f "[y]ifu_traffic_lights.py" || true; sed -i "s|^--map_dir=.*|--map_dir=/apollo/modules/map/data/carla_town10hd|" /apollo/modules/common/data/global_flagfile.txt'
  CARLA_VERSION=1.0 "${BIN}/up_all.sh"
  echo "[switch_map] Town10HD_Urban is LIVE!"
else
  echo "Usage: $0 [yifu|town10hd]" >&2
  exit 2
fi
