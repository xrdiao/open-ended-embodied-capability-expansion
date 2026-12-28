#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
while [ ! -s logs/setup-sim.exit ]; do sleep 5; done
test "$(cat logs/setup-sim.exit)" = 0
export PIP_CONFIG_FILE=/dev/null PIP_CACHE_DIR="$PWD/pip-cache" PYTHONNOUSERSITE=1 TMPDIR="$PWD/runtime/tmp"
mkdir -p "$TMPDIR"
unset PIP_INDEX_URL PIP_EXTRA_INDEX_URL PIP_TRUSTED_HOST
.simvenv/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu 'torchvision==0.22.1'
.simvenv/bin/python -m pip install --index-url https://pypi.org/simple 'lerobot[smolvla,libero]==0.4.4' 'hf-libero==0.1.6'
.simvenv/bin/python -m pip freeze > logs/pip-freeze-cpu-vla.txt
