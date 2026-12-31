#!/usr/bin/env bash
# Đường hàn phôi chữ T: MoveIt 2/KDL giải -> ROS 2 truyền lệnh -> robot trong MuJoCo.
#   bash run_ros_t.sh                 chạy, in sai số
#   bash run_ros_t.sh --view          mở thêm cửa sổ MuJoCo
#   bash run_ros_t.sh --disturbance   thêm lực 10 N lên mỏ, t = 10-10.5 s
set -eo pipefail
cd "$(dirname "$0")"
python_bin="${MUJOCO_ROS_PYTHON:-$PWD/../.venv-ros-mujoco/bin/python}"
bash ../sr5_t_welding_demo/run.sh
[[ -s generated/sr5_scene.xml ]] || "$python_bin" build_model.py
"$python_bin" build_t_scene.py
export SR5_CASE=T
exec bash run_ros.sh "$@"
