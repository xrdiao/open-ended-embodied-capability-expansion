#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
export PYTHONDONTWRITEBYTECODE=1
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 HF_HOME="$PWD/runtime/hf" PYTHONNOUSERSITE=1
export WANDB_MODE=disabled HF_HUB_DISABLE_TELEMETRY=1
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
export LIBERO_CONFIG_PATH="$PWD/runtime/libero-$$"
export PYTHONPATH="$PWD/vendor/hf-libero"
if [ -n "${OCE_ROBOSUITE_SOURCE:-}" ]; then
  export PYTHONPATH="$PYTHONPATH:$OCE_ROBOSUITE_SOURCE"
fi
mkdir -p "$LIBERO_CONFIG_PATH"
export NUMBA_CACHE_DIR="$PWD/runtime/numba"
mkdir -p "$NUMBA_CACHE_DIR"
if [ -f logs/setup-fast-sim.exit ] && [ "$(cat logs/setup-fast-sim.exit)" = 0 ]; then
  OCE_SIM_PYTHON="${OCE_SIM_PYTHON:-.fast/bin/python}"
fi
if [ "$1" = vla ]; then
  if [ -n "${OCE_GPU_TORCH_PATH:-}" ]; then
    export PYTHONPATH="$OCE_GPU_TORCH_PATH:$PYTHONPATH"
  fi
  exec "${OCE_VLA_PYTHON:-.venv/bin/python}" -u evaluate.py "$@"
fi
exec "${OCE_SIM_PYTHON:-.simvenv/bin/python}" -u evaluate.py "$@"
