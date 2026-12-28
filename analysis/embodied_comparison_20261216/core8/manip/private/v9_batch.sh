#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/.."
project="$(cd "$here/../../../../.." && pwd)"
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HOME="$PWD/upstream/cache/hf"
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export LP_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export LD_LIBRARY_PATH="$project/infrastructure/render_libs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export XDG_CACHE_HOME="$PWD/upstream/cache"
py="$project/analysis/embodied_comparison_20261215/.venv/bin/python"
for case in "$@"; do
    [[ "$case" =~ ^A05-[0-4]$ ]]
    out="results/V9-retry/$case"
    if [[ -f "results/V9/$case/result.json" || -e "$out" ]]; then
        printf 'already registered: %s\n' "$case"
        continue
    fi
    mkdir -p results/V9-retry
    log="upstream/logs/v9-retry-$case.log"
    nvidia-smi --query-gpu=timestamp,memory.used,utilization.gpu --format=csv -l 2 >"upstream/logs/v9-retry-$case-gpu.csv" &
    sampler=$!
    if {
        date -u
        time timeout 1800 nice -n 12 "$py" -B private/v9.py --case "$case" --device cuda --out "$out"
    } >"$log" 2>&1; then
        code=0
    else
        code=$?
    fi
    kill "$sampler" 2>/dev/null || true
    wait "$sampler" 2>/dev/null || true
    printf 'exit=%s\n' "$code" >>"$log"
done
