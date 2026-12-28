"""Prepare the pinned upstream GR00T checkpoints in the task resource directory."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
import json
import os, shutil, sys
from tempfile import NamedTemporaryFile
from urllib.parse import quote
from urllib.request import urlopen

REVISION = '1e1ec4f5f27e6c3e03048f693bd7c60cce04afda'
UPSTREAM = 'NVlabs/GR00T-WholeBodyControl'
MODEL_DIR = 'decoupled_wbc/sim2mujoco/resources/robots/g1'
FILES = {
    'balance.onnx': ('media', MODEL_DIR+'/policy/GR00T-WholeBodyControl-Balance.onnx',
                     'f645da599d4ca3d29ed273c8f4712620bb680d34977469ca3aeabe5bb9631c18'),
    'walk.onnx': ('media', MODEL_DIR+'/policy/GR00T-WholeBodyControl-Walk.onnx',
                  '7c82255b6905ffcc4468fa7f8ddcf7b70db168cf1042107ccab887cb6a8e5407'),
    'source/'+MODEL_DIR+'/g1_gear_wbc.yaml': ('raw',MODEL_DIR+'/g1_gear_wbc.yaml',
                    '31226a224ca8450e89d9ce17d5cb31c052192a9cbfedc8d145f1cb95627ac7a2'),
    'source/'+MODEL_DIR+'/policy/NVIDIA Open Model License': ('raw',MODEL_DIR+'/policy/NVIDIA Open Model License',
                    'a0c4f6a35dd2c858c86069d84140052831820e78f3074a2fb758bb4156b66994'),
}

def digest(path):
    h=sha256()
    with path.open("rb") as stream:
        while block:=stream.read(1024*1024):h.update(block)
    return h.hexdigest()

def prepare(directory, offline=False):
    prepared={}
    for relative, (host, path, expected) in FILES.items():
        destination=directory/relative
        workspace = Path(os.environ.get("CAP_WORKSPACE", Path.cwd())).resolve()
        cache = workspace / "artifact-cache"
        valid_local = destination.is_file() and digest(destination)==expected
        if cache.is_dir():
            runtime = workspace / "skills/robot-skill-runtime"
            sys.path.insert(0, str(runtime))
            from robot_artifact_store import artifact
            cached = cache / "sha256" / expected
            valid_cache = cached.is_file() and digest(cached)==expected
            if valid_local and valid_cache:
                prepared[relative]="reused"
                continue
            if offline and not (valid_local or valid_cache):
                raise ValueError(f'Absent or mismatched resource: {relative}')
            source = artifact(expected, workspace=workspace, legacy_path=destination)
            if not valid_local:
                destination.parent.mkdir(parents=True, exist_ok=True)
                with NamedTemporaryFile(dir=destination.parent, delete=False) as output:
                    tmp = Path(output.name)
                    try:
                        with source.open('rb') as stream:shutil.copyfileobj(stream, output)
                        output.flush()
                        if digest(tmp)!=expected:raise ValueError('Materialized SHA-256 mismatch')
                        tmp.replace(destination)
                    finally:tmp.unlink(missing_ok=True)
            prepared[relative] = 'reused' if valid_local or valid_cache else 'downloaded'
            continue
        if valid_local:
            prepared[relative]='reused'
            continue
        if offline:
            raise ValueError(f'Absent or mismatched resource: {relative}')
        host_path='media.githubusercontent.com/media' if host=='media' else 'raw.githubusercontent.com'
        url=f'https://{host_path}/{UPSTREAM}/{REVISION}/{quote(path)}'
        destination.parent.mkdir(parents=True,exist_ok=True)
        tmp=None
        try:
            with NamedTemporaryFile(dir=destination.parent,delete=False) as output:
                tmp=Path(output.name)
                with urlopen(url,timeout=40) as response:
                    while block:=response.read(1024*128):
                        output.write(block)
            if digest(tmp)!=expected:
                raise ValueError(f'Upstream SHA-256 mismatch: {relative}')
            tmp.replace(destination)
            prepared[relative]='downloaded'
        finally:
            if tmp is not None and tmp.exists():
                tmp.unlink()
    return prepared

if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('--resources',required=True,type=Path)
    p.add_argument('--offline',action='store_true')
    args=p.parse_args()
    print(json.dumps(prepare(args.resources,args.offline),indent=2))
