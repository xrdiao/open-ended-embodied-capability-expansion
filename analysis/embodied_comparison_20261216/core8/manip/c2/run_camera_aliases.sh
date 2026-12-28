#!/usr/bin/env bash
set -euo pipefail
dir="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$dir/.." && pwd)"
project="$(cd "$dir/../../../../.." && pwd)"
candidate="$(realpath "$1")"
socket_dir="$(realpath "$2")"
case "$candidate" in "$dir/incoming/"*.py) ;; *) exit 2 ;; esac
case "$socket_dir" in "$root/sockets/"*) ;; *) exit 2 ;; esac
[[ -S "$socket_dir/robot.sock" ]]
public_py="$dir/api.py"
wrapper=()
if [[ "${3:-native}" == "camera-aliases" ]]; then
    public_py="$dir/api_camera_aliases.py"
    wrapper=(--ro-bind "$dir/api.py" /controller/api_native.py)
fi
prefix="$(realpath "$(dirname "$(readlink -f "$project/.runtime/bin/python")")/..")"
exec bwrap --unshare-all --die-with-parent --clearenv     --ro-bind /usr /usr --symlink usr/bin /bin --symlink usr/lib /lib --symlink usr/lib64 /lib64     --ro-bind "$prefix" /python --ro-bind "$root/public/control.py" /controller/control.py     --ro-bind "$public_py" /controller/api.py "${wrapper[@]}" --ro-bind "$candidate" /controller/candidate.py     --ro-bind "$socket_dir" /run/public --dev /dev --proc /proc --tmpfs /tmp     --setenv PATH /python/bin:/usr/bin --setenv HOME /tmp     --setenv PYTHONNOUSERSITE 1 --setenv PYTHONDONTWRITEBYTECODE 1     --chdir /controller /python/bin/python -B /controller/candidate.py
