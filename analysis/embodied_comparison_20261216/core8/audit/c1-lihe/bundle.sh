#!/usr/bin/env bash
set -euo pipefail
cwd="$PWD"
core="$(realpath ../..)"
old="$(realpath "$core/../../embodied_comparison_20261215")"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export PYTHONPATH="$old:$old/vendor/hf-libero"
export XDG_CACHE_HOME="$cwd/runtime/cache" TMPDIR="$cwd/runtime/tmp" NUMBA_CACHE_DIR="$cwd/runtime/numba"
export LIBERO_CONFIG_PATH="$cwd/runtime/libero"
mkdir -p "$XDG_CACHE_HOME" "$TMPDIR" "$NUMBA_CACHE_DIR" "$LIBERO_CONFIG_PATH" parts
nice -n 12 strace -f -qq -e trace=openat -s 800 -o asset-open.log "$old/.fast/bin/python" -u -B reference.py
nice -n 12 python3 -B bundle.py
find -L stage -type f ! -path '*/__pycache__/*' -print0 | sort -z | nice -n 12 xargs -0 sha256sum > source-files.sha256
(cd stage && tar --dereference --exclude='__pycache__' -cf - .) | nice -n 12 zstd -1 -T2 | split -b 64M - parts/c1.tar.zst.part-
(cd parts && sha256sum c1.tar.zst.part-* > parts.sha256)
ls -lh parts
