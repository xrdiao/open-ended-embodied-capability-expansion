"""Workspace archive for the two E3 hosts."""
import json
from pathlib import Path
import shutil
import tarfile
import tempfile
import time

MUTABLE = ('work', 'artifact-cache')


def dump(path, data):
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
        name = Path(stream.name)
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.write('\n')
    name.replace(path)


def read(path, fallback=None):
    return json.loads(path.read_text()) if path.is_file() else fallback


def pack(target, directory, names):
    with tarfile.open(target, 'w') as bundle:
        for name in names:
            bundle.add(directory / name, arcname=name, recursive=True)


def unpack(archive, directory, names=None):
    # Extract into a new directory first. Only public named roots can be supplied.
    with tempfile.TemporaryDirectory(dir=directory, prefix='.incoming-') as temp:
        staging = Path(temp)
        with tarfile.open(archive) as bundle:
            members = bundle.getmembers()
            for member in members:
                path = Path(member.name)
                if (path.is_absolute() or '..' in path.parts or not path.parts
                        or (names is not None and path.parts[0] not in names)
                        or (len(path.parts) == 1 and not member.isdir() and names is not None)):
                    raise ValueError(f'Invalid workspace archive path: {member.name}')
            bundle.extractall(staging, members=members, filter='data')
        for item in staging.iterdir():
            dest = directory / item.name
            if dest.is_symlink() or dest.is_file():
                dest.unlink()
            elif dest.exists():
                shutil.rmtree(dest)
            item.rename(dest)


def iso(epoch=None):
    from datetime import datetime, timezone
    return datetime.fromtimestamp(time.time() if epoch is None else epoch, timezone.utc).isoformat()
