#!/usr/bin/env bash
# MoveIt 2/KDL giải động học nghịch cho đường hàn phôi chữ T; ghi results/trajectory.csv.
set -eo pipefail
cd "$(dirname "$0")"
export PATH=/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=89
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p results
rm -f results/trajectory.csv
python3 prepare_robot.py
python3 prepare_path.py
if ! { cmake --fresh -S . -B build -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="$(command -v python3)" \
         -DCMAKE_IGNORE_PREFIX_PATH="$HOME/miniforge3" && cmake --build build -j4; } > results/build.log 2>&1; then
    tail -20 results/build.log >&2
    echo "Biên dịch bộ giải MoveIt 2 không thành công; xem results/build.log" >&2
    exit 1
fi
./build/sr5_demo --ros-args --params-file generated/params.yaml --params-file generated/scene_params.yaml 2>&1 | tee results/run.log
