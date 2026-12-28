#!/usr/bin/env bash
set -u
cd "$(dirname "$0")"
deadline=$((SECONDS + 57600))
while [[ ! -e stop-report-refresh ]] && (( SECONDS < deadline )); do
  date -u +%FT%TZ
  python3 -B summarize_core8.py && python3 -B summarize_adapted.py && python3 -B measured_costs.py
  sleep 120
done
