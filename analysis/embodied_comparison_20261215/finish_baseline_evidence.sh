#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
until [ -s logs/formal-vla.exit ]; do sleep 5; done
until [ -s logs/formal-rua.exit ]; do sleep 5; done
.fast/bin/python inspect_pairing.py results/rua results/vla > logs/formal-baseline-pairing.jsonl
set +e
python3 summarize_baselines.py > REPORT_BASELINES.md.tmp
report_exit=$?
set -e
mv REPORT_BASELINES.md.tmp REPORT_BASELINES.md
{
  find results/{vla,rua,smoke-vla,smoke-rua,smoke-physical-fixtures,frozen-audit-replay-1,frozen-audit-replay-2} -type f -print0
  printf '%s\0' PROTOCOL.md METHODS.md PROVENANCE.md REPORT_BASELINES.md \
    evaluate.py scene.py peer_channel.py rua_policy.py vla_policy.py inspect_pairing.py \
    summarize_baselines.py run.sh setup_fast.sh start_rua.sh vendor/openrua-libero-loader-429a0ea.py \
    logs/{formal-vla.log,formal-rua.log,weight-downloads.jsonl,formal-baseline-pairing.jsonl,preflights-vs-rua.jsonl,independent-frozen-replays.jsonl}
} | sort -z | xargs -0 sha256sum > SHA256SUMS-evidence.txt
exit "$report_exit"
