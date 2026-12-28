#!/usr/bin/env bash
set -euo pipefail
core="$(cd "$(dirname "$0")" && pwd)"
old="$(realpath "$core/../../embodied_comparison_20261215")"
cd "$core"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HOME="$core/runtime/hf"
export WANDB_MODE=disabled HF_HUB_DISABLE_TELEMETRY=1 TORCHINDUCTOR_CACHE_DIR="$core/runtime/torch"
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
export XDG_CACHE_HOME="$core/runtime/cache" TMPDIR="$core/runtime/tmp"
export LIBERO_CONFIG_PATH="$core/runtime/libero-$$" NUMBA_CACHE_DIR="$core/runtime/numba"
export PYTHONPATH="$old:$old/vendor/hf-libero"
mkdir -p "$XDG_CACHE_HOME" "$TMPDIR" "$LIBERO_CONFIG_PATH" "$NUMBA_CACHE_DIR" "$HF_HOME"
exec "$old/.fast/bin/python" -u "$core/panda_additions.py" "$@"
