#!/bin/bash
set -eu
cd "$(dirname "$(realpath "$0")")"
umask 077
assets=/home/rong/atest/franka_agent_trial/sources/mujoco_menagerie/franka_emika_panda/assets
exec /usr/bin/bwrap --die-with-parent --unshare-all --bind / / --tmpfs /home --bind "$HOME" "$HOME" --dev /dev --proc /proc --tmpfs /dev/shm --ro-bind "$PWD/private/assets" "$assets" --chdir "$PWD" --setenv PYTHONDONTWRITEBYTECODE 1 --setenv ROS_LOCALHOST_ONLY 1 --setenv ROS_DOMAIN_ID 87 --setenv MUJOCO_GL osmesa --setenv OPENBLAS_NUM_THREADS 1 --setenv OMP_NUM_THREADS 1 --setenv LP_NUM_THREADS 2 /usr/bin/python3 -Bu run.py "$@"
