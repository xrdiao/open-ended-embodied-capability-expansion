#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export PIP_CONFIG_FILE=/dev/null PIP_CACHE_DIR="$PWD/pip-cache" PYTHONNOUSERSITE=1 TMPDIR="$PWD/runtime/tmp"
unset PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_TRUSTED_HOST
mkdir -p "$TMPDIR"
if [ ! -x .fast/bin/pip ]; then
  /home/sysu/miniforge3/envs/franka_ros/bin/python -m venv --system-site-packages .fast
fi
printf '%s\n' "$PWD/.simvenv/lib/python3.12/site-packages" > .fast/lib/python3.12/site-packages/comparison-cpu-torch.pth
. .fast/bin/activate
mirror=https://mirrors.ustc.edu.cn/pypi/simple
wheel=robosuite-1.4.0-py3-none-any.whl
suffix=2e/08/fe231064caaf2766d47818ca12fd8acf10dc4e762a33dabc6293e83bfead/$wheel
env -u HTTPS_PROXY -u HTTP_PROXY -u ALL_PROXY -u https_proxy -u http_proxy -u all_proxy curl -q --noproxy '*' -fLsS --connect-timeout 12 --retry 2 -C - "https://mirrors.ustc.edu.cn/pypi/packages/$suffix" -o "vendor/$wheel"
echo "aba065e7b36745738cede259457b2cb349427f3608728d867ef3a2034cb62994  vendor/$wheel" | sha256sum -c -
python -m pip install --index-url "$mirror" 'hf-libero==0.1.6' "$PWD/vendor/$wheel" 'numpy==2.2.6' 'numba==0.61.2' 'mujoco==3.3.7' 'transformers==4.57.6'
python -m pip freeze > logs/pip-freeze-fast-sim.txt
echo 0 > logs/setup-fast-sim.exit
python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torchvision==0.22.1'
python -m pip install --index-url "$mirror" 'lerobot[smolvla,libero]==0.4.4' 'hf-libero==0.1.6' 'numpy==2.2.6' 'numba==0.61.2' 'mujoco==3.3.7' 'transformers==4.57.6'
python -m pip freeze > logs/pip-freeze-fast-vla.txt
