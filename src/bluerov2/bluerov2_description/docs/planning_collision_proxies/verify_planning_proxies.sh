#!/usr/bin/env bash
set -euo pipefail
# Requires the ROS 2 Jazzy and this package's install/setup.bash to be sourced.
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
model="$script_dir/../../urdf/bluerov2.xacro"
work_dir=$(mktemp -d)
trap 'rm -rf -- "$work_dir"' EXIT
xacro "$model" hull_cog_x:=-0.0135 >"$work_dir/default.urdf"
xacro "$model" hull_cog_x:=-0.0135 planning_collision_proxies:=true >"$work_dir/planning.urdf"
check_urdf "$work_dir/default.urdf" >"$work_dir/default-check.log"
check_urdf "$work_dir/planning.urdf" >"$work_dir/planning-check.log"
python3 "$script_dir/verify_planning_proxies.py" "$work_dir/default.urdf" "$work_dir/planning.urdf"
