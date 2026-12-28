#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
/home/sysu/miniforge3/envs/franka_ros/bin/python fetch_scene_assets.py \
  lerobot/libero-assets vendor/libero-assets.json vendor/libero-assets \
  '([^/]+)/(akita_black_bowl|cookies|glazed_rim_porcelain_ramekin|plate|alphabet_soup|basket|new_salad_dressing|salad_dressing|cream_cheese|milk|tomato_sauce|butter)(/.*|[.]xml)' \
  'textures/.*'
