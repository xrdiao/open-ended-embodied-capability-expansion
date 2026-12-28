#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p artifact-cache
cd artifact-cache

revision=4960b84732b0c2ec593dccbfe963fda1bcd7b1e3
base="https://raw.githubusercontent.com/unitreerobotics/unitree_rl_lab/$revision/deploy/robots/g1_29dof/config/policy/velocity/v0"
fetch() {
    local name="$1" fragment="$2" digest="$3" temporary
    if printf '%s  %s\n' "$digest" "$name" | sha256sum --status -c; then
        return
    fi
    temporary="$(mktemp "./.$name.XXXXXX")"
    if curl -fsSL --max-time 60 "$base/$fragment" -o "$temporary" &&
       printf '%s  %s\n' "$digest" "$temporary" | sha256sum -c; then
        mv -- "$temporary" "$name"
    else
        rm -f -- "$temporary"
        return 1
    fi
}
fetch unitree-rl-lab-g1-29-velocity.onnx exported/policy.onnx \
      610c27e463a8f666aa50a06346678c00b4df3859f10b54bcc1f817c28251406f
fetch unitree-rl-lab-g1-29-deploy.yaml params/deploy.yaml \
      64b04c0596a7010f39f8ac6e9ec46dc750141063cdcf2d42c83ecc444e57bc63

