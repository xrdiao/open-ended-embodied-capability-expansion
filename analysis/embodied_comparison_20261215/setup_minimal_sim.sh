#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export PIP_CONFIG_FILE=/dev/null PIP_CACHE_DIR="$PWD/pip-cache" PYTHONNOUSERSITE=1 TMPDIR="$PWD/runtime/tmp"
unset PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_TRUSTED_HOST
mkdir -p "$TMPDIR"
if [ ! -x .physics/bin/pip ]; then
  /home/sysu/miniforge3/envs/franka_ros/bin/python -m venv --system-site-packages .physics
fi
printf '%s\n' "$PWD/.simvenv/lib/python3.12/site-packages" > .physics/lib/python3.12/site-packages/comparison-cpu-torch.pth
. .physics/bin/activate
python -m pip install --index-url https://pypi.org/simple 'numpy==2.2.6' 'numba==0.61.2' 'opencv-python-headless<4.13' 'easydict' 'termcolor' 'gymnasium' 'cloudpickle' 'future'
python -m pip install --index-url https://pypi.org/simple --no-deps 'bddl==1.0.1'
python -c 'import numpy,torch,mujoco,scipy,numba,cv2,bddl; print(numpy.__version__,torch.__version__,mujoco.__version__,scipy.__version__,numba.__version__,cv2.__version__)'
python -m pip freeze > logs/pip-freeze-minimal-sim.txt
