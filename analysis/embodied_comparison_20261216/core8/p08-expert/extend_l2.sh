#!/usr/bin/env bash
set -euo pipefail
# Next fresh independent seeds are ordered by proximity to successful practice poses
# of the same curl class. No formal state or result contributes to this order.
for seed in 2214 2264 2270 2266 2221 2224 2289 2258 2293 2218 2223 2243 2242 2227 2241 2274 2284 2226; do
  total=$(find l2-ready -mindepth 2 -maxdepth 2 -name replay-receipt.json | wc -l)
  if ((total >= 6)); then break; fi
  bash sample_l2.sh "$seed"
done
