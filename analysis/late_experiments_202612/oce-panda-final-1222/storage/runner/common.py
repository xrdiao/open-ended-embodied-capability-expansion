"""Paths and durable records for the local continuation batch."""
import hashlib
import json
import os
from pathlib import Path
import time

RUNNER = Path(__file__).resolve().parent
ROOT = RUNNER.parent
SOURCE = ROOT.parent
INPUTS = ROOT / "inputs"
SCENES = INPUTS / "scenes/panda_storage_tidy_v2"
CWM = Path("/home/lihe/Software/Anaconda3/envs/cwm")
STATES = ("state0", "state1", "state2")
PRACTICE = "state4"
BUDGET = 3600
STEPS = 36000
SEATS = ('S01','S02','S03')

def read(path):
    return json.loads(path.read_text()) if path.is_file() else None


def save(path, data):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n")
    temp.replace(path)


def append(path, **event):
    line = (json.dumps(dict(at=time.time(), **event), ensure_ascii=False) + "\n").encode()
    with path.open("ab", buffering=0) as stream:
        stream.write(line)


def sha(path):
    with path.open("rb") as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def tree(root):
    """Record readable file bytes and modes without following symlinks."""
    result = {}
    for path in sorted(root.rglob("*")):
        rel = path.relative_to(root).as_posix()
        if path.is_symlink():
            result[rel] = {"link": os.readlink(path)}
        elif path.is_dir():
            result[rel] = {"directory": True}
        elif path.is_file():
            result[rel] = {"sha256": sha(path), "mode": path.stat().st_mode & 0o777}
        else:
            result[rel] = {"special": True}
    return result

