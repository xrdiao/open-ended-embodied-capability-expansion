#!/usr/bin/env bash
set -eo pipefail
: "${ROS_DOMAIN_ID:?Set an unused ROS domain ID}"
export ROS_LOCALHOST_ONLY=1
export MUJOCO_GL="${MUJOCO_GL:-egl}"
source "${ROS_SETUP:-/opt/ros/humble/setup.bash}"
cd -- "$(dirname -- "$0")"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$PWD/.ros-log}"
exec "${ROBOT_PYTHON:-python3}" arm_server.py "$@"
