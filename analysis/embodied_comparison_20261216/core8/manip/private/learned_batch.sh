#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
cd "$here/.."
project="$(cd "$here/../../../../.." && pwd)"
export PYTHONDONTWRITEBYTECODE=1 HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1
export HF_HOME="$PWD/upstream/cache/hf" TORCH_HOME="$PWD/upstream/cache/torch" XDG_CACHE_HOME="$PWD/upstream/cache"
export TMPDIR="$PWD/upstream/tmp" PYTHONPATH="$PWD/upstream/python"
export MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
export LP_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export LD_LIBRARY_PATH="$project/infrastructure/render_libs/usr/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
py="$project/analysis/embodied_comparison_20261215/.venv/bin/python"
case "${1:?choose L1, L2-X02, or L2-P08}" in
    L1) method=L1; script=private/l1.py; task=A05; demos=dev/L1-demos; options=() ;;
    L2-X02) method=L2; script=private/l2.py; task=X02; demos=dev/L2-X02-demos; options=(--task X02) ;;
    L2-P08) method=L2; script=private/l2.py; task=P08; demos=dev/L2-P08-demos; options=(--task P08) ;;
    *) exit 2 ;;
esac
stage="$method-$task"
mkdir -p results/"$method" upstream/logs
train_out="$PWD/results/${stage}-model"
nvidia-smi --query-gpu=timestamp,memory.used,utilization.gpu --format=csv -l 3 >"upstream/logs/${stage}-gpu.csv" &
sampler=$!
trap 'kill "$sampler" 2>/dev/null || true' EXIT
if [[ ! -e "$train_out" ]]; then
    { date -u
      time nice -n 12 "$py" -B "$script" train "${options[@]}" --demos "$PWD/$demos" \
          --updates 1000 --batch-size 8 --out "$train_out"
      date -u
    } >"upstream/logs/${stage}-train.log" 2>&1
fi
if [[ $(tail -n 1 "$train_out/training.jsonl" | /usr/bin/python3 -c 'import json,sys; print(json.load(sys.stdin)["update"])') != 1000 ]]; then
    printf 'Scheduled 1000 updates not complete. See %s\n' "$train_out/training.jsonl"
    exit 1
fi
for n in 0 1 2 3 4; do
    case="$task-$n"
    out="$PWD/results/$method/$case"
    if [[ -e "$out" ]]; then
        printf 'Case already started earlier, inspect or recover its result: %s\n' "$out"
        continue
    fi
    { date -u
      code=0
      time timeout 1800 nice -n 12 "$py" -B "$script" evaluate --case "$case" --model "$train_out" --out "$out" || code=$?
      printf 'exit=%s\n' "$code"
      date -u
    } >"upstream/logs/${stage}-$case.log" 2>&1
done
"$py" -B private/register.py >audit/registered-counts.json
"$py" -B audit/verify_results.py >audit/registered-verified.json
