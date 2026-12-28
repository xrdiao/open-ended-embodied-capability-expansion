#!/usr/bin/env bash
set -e
skill="$(cd "$(dirname "$0")" && pwd)"
cd "$skill/../.."
mode="$1"
destination="$2"
shift 2
mkdir "$destination"
case "$mode" in
    button)
        start=(./practice_robot.sh start --model robot/button_practice.xml --seconds 85)
        stop=(./practice_stop.sh)
        set -- --button-only --seconds 75 "$@"
        ;;
    combined)
        start=(./practice_robot.sh start --model robot/combined_practice.xml --seconds 200)
        stop=(./practice_stop.sh)
        set -- --seconds 185 "$@"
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
trap 'exit 130' INT
trap 'exit 143' TERM
source ./env.sh
source ./ros_env.sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/skills/g1-rgbd-yellow-marker-follow:$PYTHONPATH"
python -u -B "$skill/mission.py" "$destination" "$@" >"$destination/controller.log" 2>&1

