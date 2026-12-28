#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export PIP_CACHE_DIR="$PWD/pip-cache" PIP_CONFIG_FILE=/dev/null
export PYTHONNOUSERSITE=1
unset PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_TRUSTED_HOST
mkdir -p logs vendor
PYBASE=/home/sysu/miniforge3/envs/franka_ros/bin/python
if [ ! -x .venv/bin/pip ]; then "$PYBASE" -m venv .venv; fi
.venv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cu118 'torch==2.7.1' 'torchvision==0.22.1'
.venv/bin/python -m pip install --index-url https://pypi.org/simple 'lerobot[smolvla,libero]==0.4.4'
.venv/bin/python -m pip freeze > logs/pip-freeze.txt
.venv/bin/python -c 'import torch; print(torch.__version__, torch.cuda.get_arch_list()); print(torch.ones(2,device="cuda"))'
