#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
review_dir="$PWD/review_20261216"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HOME="$PWD/runtime/hf"
export WANDB_MODE=disabled HF_HUB_DISABLE_TELEMETRY=1
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
export PYTHONPATH="$PWD/vendor/hf-libero"
export LIBERO_CONFIG_PATH="$review_dir/runtime/libero-$$"
export NUMBA_CACHE_DIR="$review_dir/runtime/numba"
export XDG_CACHE_HOME="$review_dir/runtime/cache"
export TMPDIR="$review_dir/runtime/tmp"
mkdir -p "$LIBERO_CONFIG_PATH" "$NUMBA_CACHE_DIR" "$XDG_CACHE_HOME" "$TMPDIR"
exec .fast/bin/python -u "$review_dir/diagnose_object.py" "$@"
