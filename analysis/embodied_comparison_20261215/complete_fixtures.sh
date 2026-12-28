#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
/home/sysu/miniforge3/envs/franka_ros/bin/python fetch_scene_assets.py \
  lerobot/libero-assets vendor/libero-assets.json vendor/libero-assets \
  'articulated_objects/(wooden_cabinet|flat_stove)(/.*|[.]xml)'
