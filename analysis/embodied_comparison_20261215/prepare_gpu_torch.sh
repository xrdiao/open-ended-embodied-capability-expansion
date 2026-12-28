#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
until grep -Eq 'Successfully installed .*torch-2.7.1[+]cu118' logs/setup-vla.log; do
  if [ -s logs/setup-vla.exit ] && [ "$(cat logs/setup-vla.exit)" != 0 ]; then exit 1; fi
  sleep 5
done
base="$PWD/.venv/lib/python3.12/site-packages"
mkdir -p runtime/gpu-torch
for entry in "$base"/torch "$base"/torch-*.dist-info "$base"/torchvision "$base"/torchvision-*.dist-info "$base"/torchvision.libs "$base"/torchgen "$base"/functorch "$base"/nvidia; do
  if [ -e "$entry" ]; then ln -sfn "$entry" "runtime/gpu-torch/$(basename "$entry")"; fi
done
PYTHONPATH="$PWD/runtime/gpu-torch" .fast/bin/python -u - <<'PY'
import numpy,torch,torchvision
assert numpy.__version__ == "2.2.6", numpy.__version__
assert torch.version.cuda == "11.8", torch.__version__
print(torch.__version__,torchvision.__version__,torch.cuda.get_arch_list())
d=torch.zeros((2,2),device="cuda")
print(d+d)
PY
