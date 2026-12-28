#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
project=/home/sysu/atest/franka_agent_trial
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 LP_NUM_THREADS=1
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe CUDA_VISIBLE_DEVICES=""
export LD_LIBRARY_PATH="$project/infrastructure/render_libs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$root/../manip/private"
export XDG_CACHE_HOME="$root/runtime/cache" TMPDIR="$root/runtime/tmp"
mkdir -p "$XDG_CACHE_HOME" "$TMPDIR"
cd "$root"
exec nice -n 16 "$project/.runtime/bin/python" -B "$@"
