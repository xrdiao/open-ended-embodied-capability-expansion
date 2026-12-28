#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
commit=8f1084e3132a39270c3a13ebe37270a43ece2a01
env -u HTTP_PROXY -u HTTPS_PROXY -u ALL_PROXY -u http_proxy -u https_proxy -u all_proxy curl -q --noproxy '*' -fLsS --connect-timeout 15 --retry 3 --continue-at - --output vendor/libero-original.tar.gz "https://codeload.github.com/Lifelong-Robot-Learning/LIBERO/tar.gz/$commit"
sha256sum vendor/libero-original.tar.gz
mkdir -p vendor/libero-original
tar -xf vendor/libero-original.tar.gz -C vendor/libero-original --strip-components=1
python3 - <<'PY'
import hashlib,json
from pathlib import Path
meta=json.loads(Path('vendor/libero-assets.json').read_text())
source=Path('vendor/libero-original/libero/libero/assets')
dest=Path('vendor/libero-assets')
rows=[]
for item in meta['siblings']:
    name=item['rfilename']
    if name.startswith('.') or name == 'README.md':
        continue
    f=source/name
    already=dest/name
    def check(p):
        if not p.is_file() or p.stat().st_size != item['size']:
            return None
        data=p.read_bytes()
        sha=hashlib.sha256(data).hexdigest()
        if 'lfs' in item:
            return sha if sha == item['lfs']['sha256'] else None
        oid=hashlib.sha1(f"blob {item['size']}\0".encode()+data).hexdigest()
        return sha if oid == item['blobId'] else None
    digest=check(already)
    if digest:
        rows.append({"file":name,"source":"previously-verified-dataset-asset","sha256":digest})
        continue
    digest=check(f)
    if digest:
        already.parent.mkdir(parents=True,exist_ok=True)
        already.write_bytes(f.read_bytes())
        rows.append({"file":name,"source":"official-LIBERO-archive-verified-against-HF","sha256":digest})
    else:
        rows.append({"file":name,"source":"missing_or_mismatch"})
with Path('logs/asset-archive-verify.jsonl').open('w') as out:
    for row in rows: out.write(json.dumps(row)+'\n')
from collections import Counter
counts=Counter(r["source"] for r in rows)
print(counts)
raise SystemExit(bool(counts['missing_or_mismatch']))
PY
