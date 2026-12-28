"""Opt-in evidence of actual Python execution and registered artifact reads."""
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import sys
import threading
import time
import uuid

_guard = threading.local()
_seen = set()
_digests = {}
_catalogs = {}
_PHASE = None


@contextmanager
def pause_audit():
    """Avoid treating verifier/cache I/O as policy artifact consumption."""
    before = getattr(_guard, "active", False)
    _guard.active = True
    try:
        yield
    finally:
        _guard.active = before


def file_sha(path, *, cached=True):
    stat = path.stat()
    key = (path, stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns)
    if cached and key in _digests:
        return _digests[key]
    with pause_audit(), path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    if cached:
        _digests[key] = digest
    return digest


def binding(workspace):
    try:
        link = json.loads((workspace / ".ros_connection.json").read_text())
        proc = (Path("/proc") / str(int(link["pid"])) / "stat").read_text().rsplit(")", 1)[1].split()
        if proc[0] != "Z" and proc[19] == str(link["pid_start_ticks"]):
            run = link["run"]
            return ("practice" if run.startswith("practice_") else "formal"), run
    except (OSError, ValueError, KeyError, IndexError, TypeError):
        pass
    return "offline", None


def catalog(workspace):
    """Return current registrations. Refresh if a card changes in a long-lived process."""
    roots = (workspace / "skills",)
    paths = sorted(p for root in roots if root.is_dir() for p in root.glob("*/ARTIFACTS.json"))
    signature = tuple((p, p.stat().st_mtime_ns, p.stat().st_ctime_ns) for p in paths)
    if workspace in _catalogs and _catalogs[workspace][0] == signature:
        return _catalogs[workspace][1]
    result = {}
    for path in paths:
        for row in json.loads(path.read_text()).get("artifacts", []):
            sha = row.get("sha256", "")
            name = row.get("name", "")
            if (len(sha) == 64 and set(sha) <= set("0123456789abcdef")
                    and name and name == Path(name).name and name not in {".", ".."}):
                result[(path.parent.name, name, sha)] = dict(row, skill=path.parent.name)
    rows = tuple(result.values())
    _catalogs[workspace] = signature, rows
    return rows


def emit(workspace, kind, *, phase=None, **fields):
    old = getattr(_guard, "active", False)
    _guard.active = True
    try:
        run_kind, run = phase or binding(workspace)
        row = dict(event=kind, event_id=uuid.uuid4().hex, time_ns=time.time_ns(),
                   pid=os.getpid(), run_kind=run_kind, run=run, **fields)
        raw = (json.dumps(row, ensure_ascii=True) + "\n").encode()
        fd = os.open(workspace / "evidence/provenance.jsonl",
                     os.O_WRONLY | os.O_CREAT | os.O_APPEND | os.O_NOFOLLOW, 0o600)
        try:
            os.write(fd, raw)
        finally:
            os.close(fd)
    finally:
        _guard.active = old


def install(workspace):
    global _PHASE
    workspace = Path(workspace).resolve()
    if not (workspace / "interface.json").is_file() or not (workspace / "evidence").is_dir():
        return
    roots = tuple((workspace / name).resolve() for name in ("skills",))
    _PHASE = binding(workspace)
    rows = catalog(workspace)
    names = {row["name"] for row in rows}
    sizes = {row["bytes"] for row in rows if row.get("bytes")}
    registered = {}
    for row in rows:
        registered.setdefault(row["sha256"], set()).add(row["skill"])

    def audit(event, args):
        if getattr(_guard, "active", False):
            return
        if event == "exec":
            raw = args[0].co_filename
        elif event == "import" and len(args) > 1:
            raw = args[1]
        elif event == "open" and (args[2] & os.O_ACCMODE) != os.O_WRONLY:
            raw = args[0]
        else:
            return
        if not isinstance(raw, (str, bytes)) or os.fsdecode(raw).startswith("<"):
            return
        _guard.active = True
        try:
            original = Path(os.fsdecode(raw))
            path = original.resolve()
            parent = next((p for p in roots if path.is_relative_to(p)), None)
            if event != "open" and not parent:
                return
            cache = (workspace / "artifact-cache").resolve()
            if event == "open" and not (parent or path.is_relative_to(workspace) or path.is_relative_to(cache)):
                return
            if event == "open" and original.name not in names and (not sizes or path.stat().st_size not in sizes):
                return
            if not path.is_file():
                return
            sha = file_sha(path)
            rel = (path.relative_to(parent) if parent else
                   path.relative_to(workspace) if path.is_relative_to(workspace) else
                   Path("artifact-cache") / path.relative_to(cache))
            if event != "open":
                if len(rel.parts) < 2:
                    return
                skills = (rel.parts[0],)
                rel = Path("skills") / rel
                kind = "skill_exec"
            else:
                skills = sorted(registered.get(sha, ()))
                kind = "artifact_open"
            phase = _PHASE if _PHASE[1] else binding(workspace)
            for skill in skills:
                key = (phase, kind, str(rel), sha, skill, os.getpid())
                if key not in _seen:
                    emit(workspace, kind, phase=phase, path=str(rel), sha256=sha, skill=skill)
                    _seen.add(key)
        except (OSError, ValueError):
            pass
        finally:
            _guard.active = False

    sys.addaudithook(audit)
