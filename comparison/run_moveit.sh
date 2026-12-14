#!/usr/bin/env bash
# Rebuild KDL against pinned robot sources and the packaged T fixture.
set -eo pipefail
task_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_root="$(cd -- "$task_root/.." && pwd)"
export PATH=/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
if [[ ! -f "$repo_root/external/rokae_ros2/rokae_description/urdf/xMateSR5.urdf.xacro" ]]; then
  echo "Chạy python3 fetch_sources.py từ thư mục gốc kho trước." >&2
  exit 1
fi
/usr/bin/python3 "$repo_root/trajectory/tee/prepare_robot.py"
mkdir -p "$task_root/moveit/generated" "$task_root/moveit/results"
cp "$repo_root/trajectory/tee/generated/params.yaml" "$task_root/moveit/generated/params.yaml"
cp "$task_root/inputs/targets.csv" "$task_root/inputs/scene_params.yaml" "$task_root/inputs/workpiece_mm.stl" "$task_root/moveit/generated/"
printf '{"success":false,"status":"run in progress or failed"}\n' > "$task_root/moveit/results/summary.json"
cmake -S "$task_root/moveit" -B "$task_root/moveit/build" -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 > "$task_root/moveit/results/build.log" 2>&1
cmake --build "$task_root/moveit/build" -j4 >> "$task_root/moveit/results/build.log" 2>&1
cd "$task_root/moveit"
./build/sr5_demo --ros-args --params-file generated/params.yaml --params-file generated/scene_params.yaml > results/run.log 2>&1
cat results/summary.json
