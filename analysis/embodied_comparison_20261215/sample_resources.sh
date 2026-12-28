#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
printf 'time_utc\tmem_available_kib\tgpu_used_mib\tgpu_total_mib\tgpu_util_percent\n'
for ((n=0; n<720; n++)); do
  available=$(awk '/^MemAvailable:/{print $2}' /proc/meminfo)
  gpu=$(nvidia-smi --query-gpu=memory.used,memory.total,utilization.gpu --format=csv,noheader,nounits | tr -d ' ' | tr ',' '\t')
  printf '%s\t%s\t%s\n' "$(date -u +'%FT%TZ')" "$available" "$gpu"
  if [ -s logs/formal-vla.exit ] && [ -s logs/formal-rua.exit ]; then break; fi
  sleep 5
done
