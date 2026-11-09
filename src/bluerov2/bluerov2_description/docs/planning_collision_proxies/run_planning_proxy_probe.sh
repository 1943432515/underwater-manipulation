#!/usr/bin/env bash
set -euo pipefail
# Requires the ROS 2 Jazzy and this package's install/setup.bash to be sourced.
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86}
log_path=${MOVEIT_PROBE_LOG:-/tmp/offline-moveit-proxy.log}
out_path=${MOVEIT_PROBE_OUTPUT:-$script_dir/planning_proxy_state_probe.json}
probe_script=${MOVEIT_PROBE_SCRIPT:-$script_dir/probe_planning_proxies.py}
setsid ros2 launch bluerov2_description moveit_planning_launch.py >"$log_path" 2>&1 &
launcher_pid=$!
cleanup() {
  kill -TERM -- "-$launcher_pid" 2>/dev/null || true
  wait "$launcher_pid" 2>/dev/null || true
}
trap cleanup EXIT
python3 "$probe_script" --docs-root "$script_dir/.." --output "$out_path"
