#!/usr/bin/env bash
set -eo pipefail
: "${ROS_DOMAIN_ID:?Set an unused ROS domain ID}"
export ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL="${MUJOCO_GL:-egl}" OPENBLAS_NUM_THREADS=1
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
cd -- "$(dirname -- "$0")"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/.ros-log}"
if [[ "$1" == unitree_go1 ]]; then
    shift
    exec "${ROBOT_PYTHON:-python3}" go1_server.py "$@"
fi
exec "${ROBOT_PYTHON:-python3}" wheel_server.py "$@"
