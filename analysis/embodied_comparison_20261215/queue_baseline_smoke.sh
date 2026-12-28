#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
until [ -s logs/smoke-physical-fixtures.exit ]; do sleep 5; done
test "$(cat logs/smoke-physical-fixtures.exit)" = 0
case "$1" in
  rua)
    until curl -q --noproxy '*' -fsS --max-time 5 http://127.0.0.1:18931/health >/dev/null 2>&1; do
      kill -0 "$(cat logs/rua-model-server.pid)"
      sleep 4
    done
    exec bash run.sh rua --smoke --out results/smoke-rua --turns 2
    ;;
  vla)
    until [ -s logs/setup-fast.exit ]; do sleep 5; done
    test "$(cat logs/setup-fast.exit)" = 0
    test "$(cat logs/download-vla.exit)" = 0
    test "$(cat logs/download-smolvlm2.exit)" = 0
    export OCE_VLA_PYTHON=.fast/bin/python
    exec bash run.sh vla --device cpu --smoke --out results/smoke-vla --turns 2
    ;;
esac
