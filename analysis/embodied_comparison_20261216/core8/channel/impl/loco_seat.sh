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
export PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1 OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=2
export PYTHONPATH="$core:$old:$old/vendor/hf-libero"
exec "$old/.fast/bin/python" -u "$core/channel/impl/loco_seat.py" "$@"
