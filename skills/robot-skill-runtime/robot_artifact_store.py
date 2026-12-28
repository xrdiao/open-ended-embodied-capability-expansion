"""Verified local artifact lookup, pinned downloads, and colocated model data."""
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import shutil
from tempfile import NamedTemporaryFile
from urllib.parse import urlsplit
from urllib.request import urlopen

from robot_provenance import catalog, emit, file_sha, pause_audit


def enabled(workspace):
    return workspace is not None and (Path(workspace) / "artifact-cache").is_dir()


@contextmanager
def locked(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        yield


def _put(target, row, legacy):
    sha = row["sha256"]
    if target.is_file() and file_sha(target, cached=False) == sha:
        return "hit"
    with NamedTemporaryFile(dir=target.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            if legacy is not None and legacy.is_file() and file_sha(legacy, cached=False) == sha:
                with legacy.open("rb") as source:
                    shutil.copyfileobj(source, stream)
                action = "seed"
            else:
                url = row.get("url", "")
                if urlsplit(url).scheme != "https":
                    raise FileNotFoundError("No pinned HTTPS source for " + row["name"])
                with urlopen(url, timeout=30) as source:
                    if urlsplit(source.geturl()).scheme != "https":
                        raise ValueError("Artifact redirected away from HTTPS")
                    expected = row.get("bytes")
                    remaining = expected + 1 if expected else None
                    while remaining is None or remaining > 0:
                        block = source.read(1024 * 1024 if remaining is None else min(remaining, 1024 * 1024))
                        if not block:
                            break
                        stream.write(block)
                        if remaining is not None:
                            remaining -= len(block)
                    if remaining is not None and remaining != 1:
                        raise ValueError("Artifact length mismatch: " + row["name"])
                action = "download"
            stream.flush()
            if file_sha(temporary, cached=False) != sha:
                raise ValueError("Artifact hash mismatch: " + row["name"])
            temporary.chmod(0o444)
            temporary.replace(target)
            return action
        finally:
            temporary.unlink(missing_ok=True)


def artifact(identifier, *, workspace=None, legacy_path=None):
    """Use a registered SHA256 or an unambiguous registered name."""
    workspace = Path(workspace or os.environ.get("CAP_WORKSPACE") or Path.cwd()).resolve()
    cache = workspace / "artifact-cache"
    if not cache.is_dir():
        raise FileNotFoundError("No authorized artifact store for this workspace")
    rows = catalog(workspace)
    matches = [r for r in rows if identifier in (r["sha256"], r["name"])]
    choices = {(r["name"], r["sha256"], r.get("bundle")) for r in matches}
    if len(choices) != 1:
        raise ValueError("Unregistered or ambiguous artifact: " + identifier)
    selected = matches[0]
    bundle = selected.get("bundle")
    members = [r for r in rows if r["skill"] == selected["skill"] and r.get("bundle") == bundle] if bundle else [selected]
    folder = cache / "bundles" / (bundle or selected["sha256"])
    if bundle is not None and (len(bundle) != 64 or set(bundle) - set("0123456789abcdef")):
        raise ValueError("Artifact bundle must be a SHA256")
    legacy_path = Path(legacy_path) if legacy_path is not None else None
    with locked(cache / "locks" / ("bundle-" + folder.name)):
        folder.mkdir(parents=True, exist_ok=True)
        for row in members:
            target = cache / "sha256" / row["sha256"]
            old = legacy_path.with_name(row["name"]) if legacy_path is not None else None
            if row["name"] == selected["name"]:
                old = legacy_path
            with locked(cache / "locks" / row["sha256"]), pause_audit():
                target.parent.mkdir(parents=True, exist_ok=True)
                action = _put(target, row, old)
            link = folder / row["name"]
            desired = Path("../..") / "sha256" / row["sha256"]
            if not (link.is_symlink() and Path(os.readlink(link)) == desired):
                temporary = folder / ("." + row["name"] + ".tmp")
                temporary.unlink(missing_ok=True)
                temporary.symlink_to(desired)
                temporary.replace(link)
            emit(workspace, "artifact_resolve", action=action, sha256=row["sha256"], skill=row["skill"],
                 path=str(link.relative_to(workspace)), source=row.get("url"), version=row.get("version"))
    return folder / selected["name"]
