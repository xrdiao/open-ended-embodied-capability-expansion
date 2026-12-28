#!/usr/bin/env bash
set -e
script_dir="$(cd "$(dirname "$0")" && pwd)"
cd "$script_dir/../.."
mode="$1"
destination="$2"
shift 2
mkdir -p "$destination"
if [[ -e "$destination/start.json" ]]; then
    echo "Use a fresh evidence directory" >&2
    exit 73
fi
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
case "$mode" in
    practice)
        start=(./practice_robot.sh start --model "${G1_PRACTICE_MODEL:-robot/follow_practice.xml}" --seconds 240)
        stop=(./practice_stop.sh)
        ;;
    formal)
        start=(./start_robot.sh)
        stop=(./stop_robot.sh)
        ;;
    *) exit 64 ;;
esac
cleanup() {
    rc=$?
    "${stop[@]}" >"$destination/stop.json" 2>"$destination/stop.stderr" || true
    ./status_robot.sh >"$destination/status-after.json" 2>"$destination/status-after.stderr" || true
    printf '%s\n' "$rc" >"$destination/exit_code"
}
"${start[@]}" >"$destination/start.json" 2>"$destination/start.stderr"
trap cleanup EXIT
source ./env.sh
source ./ros_env.sh
python -u -B "$script_dir/g1_run.py" "$destination" "$@" >"$destination/controller.log" 2>&1

