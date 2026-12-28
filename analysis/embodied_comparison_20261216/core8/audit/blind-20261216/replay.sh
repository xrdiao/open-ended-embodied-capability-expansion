#!/usr/bin/env bash
set -euo pipefail
out="$(cd "$(dirname "$0")" && pwd)"
core="$(realpath "$out/../..")"
project="$(realpath "$core/../../..")"
old="$(realpath "$core/../../embodied_comparison_20261215")"
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 LP_NUM_THREADS=1
export XDG_CACHE_HOME="$out/runtime/cache" TMPDIR="$out/runtime/tmp" NUMBA_CACHE_DIR="$out/runtime/numba" HF_HOME="$out/runtime/hf"
export LIBERO_CONFIG_PATH="$out/runtime/libero" TORCH_HOME="$out/runtime/torch" MESA_SHADER_CACHE_DIR="$out/runtime/mesa"
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
mkdir -p "$XDG_CACHE_HOME" "$TMPDIR" "$NUMBA_CACHE_DIR" "$HF_HOME" "$LIBERO_CONFIG_PATH" "$TORCH_HOME" "$MESA_SHADER_CACHE_DIR"
if [[ "$1" == panda ]]; then
    export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
    export PYTHONPATH="$old:$old/vendor/hf-libero"
    exec nice -n 16 "$old/.fast/bin/python" -u -B "$out/replay.py" panda
fi
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe CUDA_VISIBLE_DEVICES=""
export LD_LIBRARY_PATH="$project/infrastructure/render_libs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="$core/manip/private"
exec nice -n 16 "$project/.runtime/bin/python" -u -B "$out/replay.py" p08
