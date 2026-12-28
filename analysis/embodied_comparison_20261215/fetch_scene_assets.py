#!/usr/bin/env python3
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import time

parser = argparse.ArgumentParser()
parser.add_argument('repo')
parser.add_argument('metadata', type=Path)
parser.add_argument('dest', type=Path)
parser.add_argument('patterns', nargs='+', help='Full-match regular expressions')
args = parser.parse_args()
meta = json.loads(args.metadata.read_text())
assert meta.get('id', meta.get('modelId')) == args.repo
assert not meta.get('gated') and not meta.get('private')
revision = meta['sha']
assert re.fullmatch('[0-9a-f]{40}', revision)
args.dest.mkdir(parents=True, exist_ok=True)
ledger = Path('logs/asset-downloads.jsonl')
plain = {k: v for k, v in os.environ.items()
         if k.lower() not in {'http_proxy', 'https_proxy', 'all_proxy', 'no_proxy',
                              'hf_token', 'hugging_face_hub_token'}}
proxy_keys = {'http_proxy', 'https_proxy', 'all_proxy'}
proxied = plain | {k: v for k, v in os.environ.items() if k.lower() in proxy_keys}

def record(**row):
    row.update(repo=args.repo, revision=revision, utc=time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()))
    with ledger.open('a') as handle:
        handle.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(json.dumps(row, ensure_ascii=False), flush=True)

def verify(path, item):
    if not path.is_file() or path.stat().st_size != item['size']:
        return None
    with path.open('rb') as handle:
        digest = hashlib.file_digest(handle, 'sha256').hexdigest()
    if 'lfs' in item:
        return digest if digest == item['lfs']['sha256'] else None
    git_digest = hashlib.sha1(f"blob {item['size']}\x00".encode() + path.read_bytes()).hexdigest()
    return digest if git_digest == item['blobId'] else None

def fetch(item):
    name = item['rfilename']
    assert re.fullmatch(r'[A-Za-z0-9_./-]+', name) and '..' not in name.split('/')
    target = args.dest / name
    target.parent.mkdir(parents=True, exist_ok=True)
    part = target.with_name(target.name + '.part')
    for candidate in (target, part):
        digest = verify(candidate, item)
        if digest:
            if candidate == part:
                part.replace(target)
            record(file=name, tier='verified-local', size=item['size'], sha256=digest)
            return
    if part.exists() and part.stat().st_size >= item['size']:
        part.unlink()
    suffix = f'datasets/{args.repo}/resolve/{revision}/{name}'
    routes = [
        ('official-direct', f'https://huggingface.co/{suffix}', plain, ['--noproxy', '*']),
        ('mirror-direct', f'https://hf-mirror.com/{suffix}', plain, ['--noproxy', '*']),
        ('official-existing-proxy', f'https://huggingface.co/{suffix}', proxied, ['--noproxy', '']),
    ]
    for tier, url, environment, bypass in routes:
        if tier.endswith('proxy') and not any(k.lower() in proxy_keys and v for k, v in environment.items()):
            record(file=name, tier=tier, source=url, status='no process proxy configured')
            continue
        for attempt in range(1, 4):
            before = part.stat().st_size if part.exists() else 0
            result = subprocess.run(
                ['curl', '-q', *bypass, '--location', '--fail', '--silent', '--show-error',
                 '--connect-timeout', '12', '--speed-limit', '1024', '--speed-time', '30',
                 '--max-time', '1800', '--continue-at', '-', '--output', str(part),
                 '--write-out', 'http=%{http_code} received=%{size_download}', url],
                env=environment, capture_output=True, text=True)
            after = part.stat().st_size if part.exists() else 0
            digest = verify(part, item)
            error = re.sub(r'(?i)https?://[^\s]+', '[URL redacted]', result.stderr.strip())
            if tier.endswith('proxy') and error:
                error = f'curl exit {result.returncode} (proxy endpoint omitted)'
            record(file=name, tier=tier, source=url, attempt=attempt, resume_bytes=before,
                   size=after, expected_size=item['size'], response=result.stdout,
                   exit_code=result.returncode, error=error, sha256=digest)
            if digest:
                part.replace(target)
                return
            if after >= item['size'] or result.returncode == 33:
                part.unlink(missing_ok=True)
            if result.returncode == 22 or (result.returncode == 0 and after == 0):
                break
            time.sleep(2 * attempt)
    raise RuntimeError(f'No validated source for {args.repo}/{name}')

selected = [item for item in meta['siblings']
            if any(re.fullmatch(pattern, item['rfilename']) for pattern in args.patterns)]
assert selected
from concurrent.futures import ThreadPoolExecutor
with ThreadPoolExecutor(max_workers=3) as pool:
    list(pool.map(fetch, sorted(selected, key=lambda item: item['size'], reverse=True)))
