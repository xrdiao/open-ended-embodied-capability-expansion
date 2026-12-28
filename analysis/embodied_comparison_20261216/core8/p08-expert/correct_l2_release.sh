#!/usr/bin/env bash
set -u
# These offsets follow the measured pre-existing failed release footprint for
# that independent training seed. Retain both the original and revised runs.
for spec in '2204 .058 .011 .084' '2202 .058 .017 .084' '2205 .012 .024 .084'; do
  count=$(find l2-ready -mindepth 2 -maxdepth 2 -name replay-receipt.json | wc -l)
  if ((count>=6)); then break; fi
  read -r seed dx dy height <<< "$spec"
  [[ ! -e "l2-ready/$seed" ]] || continue
  out="runs/l2-$seed-release-correction"
  /usr/bin/time -p timeout 65s bash run.sh physical_sweep_v10.py "$seed" "$out" --release "$dx" "$dy" "$height" > "$out.log" 2>&1
  printf '%s\n' "$?" > "$out.exit"
  if python3 -B -c 'import json,sys;sys.exit(not json.load(open(sys.argv[1]))["success"])' "$out/result.json" 2>/dev/null; then
    /usr/bin/time -p timeout 110s bash run.sh encode_training.py "$out" "l2-ready/$seed" > "l2-ready/$seed.log" 2>&1
    printf '%s\n' "$?" > "l2-ready/$seed.exit"
  fi
  if [[ -f "l2-ready/$seed/replay-receipt.json" ]]; then
    printf '%s accepted after release correction\n' "$seed"
  else
    printf '%s did not pass after release correction\n' "$seed"
  fi
done
