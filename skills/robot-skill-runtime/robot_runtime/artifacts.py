"""Capture provenance for an observed acquisition or artifact reuse."""
from pathlib import Path
import time

from robot_provenance import file_sha


def record_artifact(workspace, name, path, source, version, action):
    from .cap_dispatch import append, run_binding

    root = Path(workspace).resolve()
    file = (root / path).resolve()
    if not file.is_relative_to(root) or not file.is_file():
        raise ValueError('record an artifact file inside the workspace')
    if action not in ('fetched', 'reused') or not all(v.strip() for v in (name, source, version)):
        raise ValueError('artifact name, source, version and action are required')
    with file.open('rb') as stream:
        digest = hashlib.file_digest(stream, 'sha256').hexdigest()
    event = dict(phase='artifact', name=name[:150], source=source[:400], version=version[:180],
                 action=action, path=file.relative_to(root).as_posix(), sha256=digest,
                 time_ns=time.time_ns(), **run_binding(root))
    append(root, event)
    return event
