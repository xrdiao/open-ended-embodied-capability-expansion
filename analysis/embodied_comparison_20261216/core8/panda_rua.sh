#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
old="$(realpath ../../embodied_comparison_20261215)"
vendor="$old/vendor/llama-b12977-ubuntu-vulkan-x64/llama-server"
qwen="$old/weights/qwen3-vl-4b"
url=http://127.0.0.1:18936
deadline=$((SECONDS + 3600))

until test -f logs/panda-vla.exit; do
    if (( SECONDS >= deadline )); then exit 35; fi
    sleep 10
done
until nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader,nounits \
    | awk -F, 'NR==1 {exit !($1<2500 && $2<15)}'; do
    if (( SECONDS >= deadline )); then exit 36; fi
    sleep 20
done
awk '$1=="MemAvailable:" && $2<5500000 {exit 1}' /proc/meminfo
if curl -q --noproxy '*' -s --max-time 1 "$url/health" >/dev/null; then
    printf '%s\n' "Registered loopback port occupied." >&2
    exit 37
fi
export LLAMA_LOG_COLORS=off
printf 'sysu resource admission\n'
nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu --format=csv
free -m
nice -n 10 "$vendor" --host 127.0.0.1 --port 18936 --alias Qwen3VL-4B-Instruct-Q4_K_M \
  --model "$qwen/Qwen3VL-4B-Instruct-Q4_K_M.gguf" \
  --mmproj "$qwen/mmproj-Qwen3VL-4B-Instruct-Q8_0.gguf" \
  --offline --no-webui --device Vulkan0 --n-gpu-layers 99 --fit off \
  --ctx-size 8192 --parallel 1 --flash-attn off --cache-ram 0 --threads 4 > logs/panda-rua-model.log 2>&1 &
model_pid=$!
trap 'kill "$model_pid" 2>/dev/null || true; wait "$model_pid" 2>/dev/null || true' EXIT
ready_deadline=$((SECONDS + 180))
until curl -q --noproxy '*' -fsS --max-time 3 "$url/health"; do
    kill -0 "$model_pid"
    if (( SECONDS >= ready_deadline )); then exit 38; fi
    sleep 3
done
mkdir -p results/rua
nice -n 10 bash panda_additions.sh rua --url "$url" --out results/rua --turns 14 --wall-seconds 900
