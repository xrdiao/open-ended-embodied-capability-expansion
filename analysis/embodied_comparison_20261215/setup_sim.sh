#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export PIP_CONFIG_FILE=/dev/null PIP_CACHE_DIR="$PWD/pip-cache" PYTHONNOUSERSITE=1
unset PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_TRUSTED_HOST
if [ ! -x .simvenv/bin/pip ]; then /home/sysu/miniforge3/envs/franka_ros/bin/python -m venv .simvenv; fi
.simvenv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torch==2.7.1'
.simvenv/bin/python -m pip install --index-url https://pypi.org/simple 'hf-libero==0.1.6' 'numpy<2.3' 'numba<0.63'
.simvenv/bin/python -m pip freeze > logs/pip-freeze-sim.txt
