#!/usr/bin/env bash
# Read-only diagnostics: does not start docking or publish velocity commands.
set -euo pipefail

if ! command -v ros2 >/dev/null 2>&1; then
  echo 'Source /opt/ros/humble/setup.bash and install/setup.bash first.' >&2
  exit 1
fi

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
output_dir=${1:-"/tmp/fishbot_dock_debug_$(date +%Y%m%d_%H%M%S)"}
# Refuse an existing destination so evidence from different runs stays separate.
mkdir -- "$output_dir"
output_dir=$(cd -- "$output_dir" && pwd)
snapshot="$output_dir/graph.txt"

ros2 node list > "$snapshot" 2>&1 || true
for topic in /scan /odom /tf /tf_static /docking/status; do
  ros2 topic info "$topic" --verbose >> "$snapshot" 2>&1 || true
done
ros2 param get /tf_pub laser_yaw_deg > "$output_dir/laser_yaw.txt" 2>&1 || true
ros2 param dump /fishbot_auto_dock > "$output_dir/dock_parameters.yaml" 2>&1 || true

echo "Recording to $output_dir/bag. Reproduce once, then press Ctrl-C."
echo 'Robot motion must be started separately using your normal controls.'
exec ros2 bag record --output "$output_dir/bag" \
  --qos-profile-overrides-path "$script_dir/../config/dock_debug_qos.yaml" \
  /scan /odom /odom_rf2o /imu /tf /tf_static \
  /cmd_vel /cmd_vel_nav /docking/detection /docking/markers \
  /docking/locked_markers /docking/status /battery
