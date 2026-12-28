#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
for flavor in ubuntu-x64 ubuntu-vulkan-x64; do
  name=llama-b12977-bin-$flavor.tar.gz
  env -u HTTPS_PROXY -u HTTP_PROXY -u ALL_PROXY -u https_proxy -u http_proxy -u all_proxy curl -q --noproxy '*' -fSL --retry 2 --connect-timeout 12 -C - -o "vendor/$name" "https://github.com/ggml-org/llama.cpp/releases/download/b12977/$name"
  expected=$(python3 - "$name" <<'PY'
import html,re,sys
from pathlib import Path
text=html.unescape(Path('vendor/llama-assets.html').read_text())
start=text.index(sys.argv[1])
value=re.search(r'sha256:([a-f0-9]{64})',text[start:])
if value: print(value.group(1))
PY
)
  if [ -n "$expected" ]; then echo "$expected  vendor/$name" | sha256sum -c -; fi
  sha256sum "vendor/$name"
  mkdir -p "vendor/llama-b12977-$flavor"
  tar -xf "vendor/$name" -C "vendor/llama-b12977-$flavor" --strip-components=1
  "vendor/llama-b12977-$flavor/llama-server" --version || true
done
