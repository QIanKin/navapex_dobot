#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="${SCHEDULE_ROS_DOMAIN_ID:-87}"
export ROS_LOCALHOST_ONLY=1

/usr/bin/python3 "$script_dir/view_schedule_map.py" "$@" --check-maps
/usr/bin/python3 "$script_dir/view_schedule_map.py" "$@" &
viewer_pid=$!
cleanup() {
    kill -TERM "$viewer_pid" "$rviz_pid" 2>/dev/null || true
    wait "$viewer_pid" "$rviz_pid" 2>/dev/null || true
}

rviz2 -d "$script_dir/schedule_map.rviz" &
rviz_pid=$!
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
wait -n "$viewer_pid" "$rviz_pid"
