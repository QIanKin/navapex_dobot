#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$script_dir/../../../.." && pwd)"
map_viewer="$workspace/planning/schedule/test/view_schedule_map.py"
map_dir="$workspace/planning/schedule/map"

source /opt/ros/humble/setup.bash
# Use the Humble system Python when launched from a Conda shell.
export PATH="/usr/bin:$PATH"
: "${SCHEDULE_TEST_BUILD_DIR:=/tmp/navapex-scheduler-test-build}"
install_dir="${SCHEDULE_TEST_BUILD_DIR}-install"
colcon --log-base "${SCHEDULE_TEST_BUILD_DIR}-log" build \
    --base-paths "$script_dir/.." --packages-select schedule_scheduler \
    --build-base "$SCHEDULE_TEST_BUILD_DIR" --install-base "$install_dir" \
    --cmake-args -DBUILD_SCHEDULE_RVIZ_TEST=ON \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
source "$install_dir/local_setup.bash"
scheduler="$(ros2 pkg prefix schedule_scheduler)/lib/schedule_scheduler/scheduler"
test -x "$scheduler"
export ROS_DOMAIN_ID="${SCHEDULE_TEST_ROS_DOMAIN_ID:-89}"
export ROS_LOCALHOST_ONLY=1
/usr/bin/python3 "$map_viewer" --map-dir "$map_dir" --check-maps

pids=()
cleanup() {
    if ((${#pids[@]})); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$scheduler" --ros-args \
    -p "map_dir:=$map_dir" -p pose_topic:=/schedule/test/pose \
    -p pose_child_frame:=base_link \
    -p goal_topic:=/schedule/test/goal -p pose_z_offset:=0.0 -p project_goal_to_floor:=true &
pids+=("$!")
/usr/bin/python3 "$map_viewer" --map-dir "$map_dir" --preview-voxel 0.10 &
pids+=("$!")
/usr/bin/python3 "$script_dir/simulate_route.py" --map-dir "$map_dir" &
pids+=("$!")
QT_FONT_DPI="${QT_FONT_DPI:-96}" rviz2 -d "$script_dir/scheduler_test.rviz" &
pids+=("$!")
wait -n "${pids[@]}"
