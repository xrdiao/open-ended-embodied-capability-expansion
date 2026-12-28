#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
old="$(realpath ../../embodied_comparison_20261215)"
mkdir -p results/vla results/rua
export LLAMA_LOG_COLORS=off
wrapper="$old/vendor/llama-b12977-ubuntu-vulkan-x64/llama-server"
qwen="$old/weights/qwen3-vl-4b"

for index in 4 5 6 7 8 9; do
    nice -n 10 bash panda_eval.sh vla --device cpu --index "$index" --out results/vla --wall-seconds 900
done

printf 'GPU and memory before R0\n'
nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits
free -b
