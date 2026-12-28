#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export LLAMA_LOG_COLORS=off
exec vendor/llama-b12977-ubuntu-vulkan-x64/llama-server \
  --host 127.0.0.1 --port 18931 --alias Qwen3VL-4B-Instruct-Q4_K_M \
  --model weights/qwen3-vl-4b/Qwen3VL-4B-Instruct-Q4_K_M.gguf \
  --mmproj weights/qwen3-vl-4b/mmproj-Qwen3VL-4B-Instruct-Q8_0.gguf \
  --offline --no-webui --device Vulkan0 --n-gpu-layers 99 --fit off \
  --ctx-size 8192 --parallel 1 --flash-attn off --cache-ram 0 --threads 4
