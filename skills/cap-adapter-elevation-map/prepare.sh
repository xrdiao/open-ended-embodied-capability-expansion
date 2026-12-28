#!/usr/bin/env bash
set -euo pipefail
ws=$(pwd -P)
skill="$ws/skills/observed-elevation-mapping"
build="$ws/work/cap-fastdem-build"
src="$ws/work/cap-fastdem-source"
if [[ ! -d "$src/.git" ]]; then
  git clone --depth 1 --branch v0.3.1 https://github.com/Ikhyeon-Cho/FastDEM.git "$src"
fi
test "$(git -C "$src" rev-parse HEAD)" = ce73b676f75c5f436333e5966762444124c5b241
test -z "$(git -C "$src" status --porcelain --untracked-files=no)"
cmake -S "$skill" -B "$build" -DFASTDEM_SOURCE="$src/fastdem" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXE_LINKER_FLAGS="-L${CONDA_PREFIX:-/usr}/lib -Wl,-rpath,${CONDA_PREFIX:-/usr}/lib -Wl,-rpath-link,${CONDA_PREFIX:-/usr}/lib"
cmake --build "$build" --parallel 2
python -B - <<'PY'
import hashlib,json
from pathlib import Path
p=Path('work/cap-fastdem-build/observed_elevation')
Path('work/cap-fastdem-build/receipt.json').write_text(json.dumps({'binary':str(p),'binary_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'source_commit':'ce73b676f75c5f436333e5966762444124c5b241'},indent=2)+'\n')
PY
