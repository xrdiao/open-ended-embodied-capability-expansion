#!/usr/bin/env bash
set -euo pipefail
dir="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$dir/.." && pwd)"
cd "$root"
case_id="${1:?provide a frozen case ID}"
[[ "$case_id" =~ ^(P08|X02)-[0-4]$ ]]
candidate="$dir/incoming/${case_id%-*}.py"
[[ -r "$candidate" ]]
socket_dir="sockets/C2-$case_id"
seat="results/C2/$case_id"
attempt="c2/launch/$case_id"
[[ ! -e "$seat" && ! -e "$attempt" ]]
mkdir -p "$socket_dir" "$attempt"
sha256sum "$candidate" c2/api.py public/control.py >"$attempt/bindings.sha256"
bash private/run.sh seat --case "$case_id" --out "$seat" --socket "$socket_dir/robot.sock" >"$attempt/seat.log" 2>&1 &
driver=$!
trap 'kill "$driver" 2>/dev/null || true' EXIT
for _ in $(seq 1 120); do
    [[ ! -S "$socket_dir/robot.sock" ]] || break
    if ! kill -0 "$driver" 2>/dev/null; then
        wait "$driver"
        exit 1
    fi
    sleep .10
done
[[ -S "$socket_dir/robot.sock" ]]
code=0
timeout 5100 bash c2/run.sh "$candidate" "$socket_dir" >"$attempt/program.log" 2>&1 || code=$?
printf 'exit=%s\n' "$code" >"$attempt/program-exit.txt"
if [[ -d "$seat/formal" && ! -f "$seat/formal/result.json" && -S "$socket_dir/robot.sock" ]]; then
    # Close an ended candidate's submitted trajectory without sending commands or a report.
    python3 -B public/control.py --socket "$socket_dir/robot.sock" finish >"$attempt/close-response.json" || true
fi
if [[ ! -d "$seat/formal" ]]; then
    printf 'The generated program exited before opening an observed formal episode.\n' >"$attempt/blocked.txt"
    exit 2
fi
wait "$driver"
