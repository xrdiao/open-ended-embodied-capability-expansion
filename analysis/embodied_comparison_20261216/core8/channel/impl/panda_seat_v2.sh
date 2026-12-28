#!/usr/bin/env bash
set -euo pipefail
core="$(cd "$(dirname "$0")/../.." && pwd)"
# Apply admissions to OCE only. Ordinary C1 startup is unchanged.
case "${1##*/}" in
    *-o1|*-o2)
        admit=(--enter "${1##*/}")
        for argument in "$@"; do
            if [[ "$argument" == --resume-practice ]]; then
                admit+=(--resume-existing)
            fi
        done
        python3 -B "$core/channel/impl/seat_admission.py" "${admit[@]}"
        ;;
esac
old="$(realpath "$core/../../embodied_comparison_20261215")"
cd "$core"
export MUJOCO_GL=egl PYOPENGL_PLATFORM=egl MUJOCO_EGL_DEVICE_ID=0
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
export XDG_CACHE_HOME="$core/runtime/cache" TMPDIR="$core/runtime/tmp"
export LIBERO_CONFIG_PATH="$core/runtime/libero-$$" NUMBA_CACHE_DIR="$core/runtime/numba"
export PYTHONPATH="$core:$old:$old/vendor/hf-libero"
mkdir -p "$XDG_CACHE_HOME" "$TMPDIR" "$LIBERO_CONFIG_PATH" "$NUMBA_CACHE_DIR"
exec "$old/.fast/bin/python" -u "$core/channel/impl/panda_seat_v2.py" "$@"
