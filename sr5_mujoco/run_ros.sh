#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
case="${SR5_CASE:-V}"  # run_ros_t.sh đặt T

python_bin="${MUJOCO_ROS_PYTHON:-$PWD/../.venv-ros-mujoco/bin/python}"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-90}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

if [[ "$case" == T ]]; then
    :  # run_ros_t.sh đã giải MoveIt 2 và dựng cảnh
elif [[ "${1:-}" == "--replan" || ! -s ../sr5_v_welding_demo/results/trajectory.csv ]]; then
    if [[ "${1:-}" == "--replan" ]]; then
        shift
    fi
    bash ../sr5_v_welding_demo/run.sh
    "$python_bin" build_model.py
elif [[ ! -s generated/sr5_scene.xml ]]; then
    "$python_bin" build_model.py
fi

"$python_bin" ros_trajectory.py serve --case "$case" "$@" &
server_pid=$!
client_pid=""
cleanup() {
    for pid in "$server_pid" "$client_pid"; do
        if [[ -n "$pid" ]]; then
            kill -TERM "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$python_bin" ros_trajectory.py send --case "$case" &
client_pid=$!
status=0
wait -n -p finished "$server_pid" "$client_pid" || status=$?
if [[ "$finished" == "$server_pid" ]]; then
    echo "Máy chủ MuJoCo đã dừng trước khi hoàn thành quỹ đạo." >&2
    exit 1
fi
exit "$status"
