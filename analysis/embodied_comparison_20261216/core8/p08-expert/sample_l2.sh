#!/usr/bin/env bash
set -u
mkdir -p runs l2-ready
accepted=0
for seed in "$@"; do
  out="runs/l2-$seed"
  if [[ ! -d "$out" ]]; then
    /usr/bin/time -p timeout 65s bash run.sh physical_sweep_v10.py "$seed" "$out" --release .052 .003 .084 > "$out.log" 2>&1
    printf '%s\n' "$?" > "$out.exit"
  fi
  if python3 -B -c 'import json,sys; p=sys.argv[1]; d=json.load(open(p+"/result.json"));sys.exit(not d["success"])' "$out" 2>/dev/null; then
    if [[ ! -e "l2-ready/$seed/demo.npz" ]]; then
      /usr/bin/time -p timeout 110s bash run.sh encode_training.py "$out" "l2-ready/$seed" > "l2-ready/$seed.log" 2>&1
      printf '%s\n' "$?" > "l2-ready/$seed.exit"
    fi
    if [[ -f "l2-ready/$seed/replay-receipt.json" ]]; then
      ((accepted+=1))
      printf 'accepted seed %s (%s of 6)\n' "$seed" "$accepted"
    else
      printf 'physical success seed %s, replay encoding pending\n' "$seed"
    fi
  else
    printf 'seed %s did not pass\n' "$seed"
  fi
  if ((accepted>=6)); then break; fi
done
printf 'accepted in this batch: %s\n' "$accepted"
