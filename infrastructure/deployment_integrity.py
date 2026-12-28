"""Hash only an entry and its declared runtime dependencies; never launch it."""
from hashlib import sha256
from pathlib import Path, PurePosixPath
import json


def file_sha256(path):
    digest = sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _path(root, relative):
    relative = PurePosixPath(relative)
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError(f"Invalid deployment path: {relative}")
    candidate = root.joinpath(*relative.parts)
    if not candidate.resolve().is_relative_to(root.resolve()):
        raise ValueError(f"Deployment dependency escapes workspace: {relative}")
    return candidate


def python_tree_sha256(directory, relative_root):
    """ARTIFACTS.json convention: POSIX path, NUL, then binary file SHA-256."""
    digest = sha256()
    for path in sorted(Path(directory).rglob("*.py"),
                       key=lambda item: item.relative_to(relative_root).as_posix()):
        digest.update(path.relative_to(relative_root).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(bytes.fromhex(file_sha256(path)))
    return digest.hexdigest()


def validate_deployment(workspace, argv, manifest):
    """Validate a frozen declaration. Extra documentation is outside this contract."""
    root = Path(workspace)
    if manifest.get("schema_version") != 1:
        raise ValueError("Unsupported deployment declaration")
    entry = manifest["entry"]
    if not argv or PurePosixPath(argv[0]).as_posix() != entry["path"]:
        raise ValueError("Invocation does not use the declared entry")
    required = {entry["path"]: entry["sha256"], **manifest["dependencies"]}
    checked = {}
    for name, expected in required.items():
        path = _path(root, name)
        if not path.is_file():
            raise ValueError(f"Missing declared dependency: {name}")
        actual = file_sha256(path)
        if actual != expected:
            raise ValueError(f"SHA-256 mismatch for declared dependency: {name}")
        checked[name] = actual
    trees = {}
    for item in manifest.get("python_trees", []):
        directory = _path(root, item["path"])
        relative_root = _path(root, item["relative_to"])
        if not directory.is_dir():
            raise ValueError(f"Missing declared Python dependency: {item['path']}")
        actual = python_tree_sha256(directory, relative_root)
        if actual != item["sha256"]:
            raise ValueError(f"SHA-256 mismatch for declared Python tree: {item['path']}")
        trees[item["path"]] = actual
    for group in manifest.get("dependency_globs", []):
        directory = _path(root, group["directory"])
        observed = {p.relative_to(root).as_posix() for p in directory.glob(group["glob"]) if p.is_file()}
        if observed != set(group["members"]):
            raise ValueError(f"Declared runtime dependency set changed: {group['directory']}")
    return {
        "schema_version": 1,
        "entry": entry["path"],
        "required_files_unchanged": True,
        "checked_files": checked,
        "checked_python_trees": trees,
        "declaration_sha256": sha256(json.dumps(manifest, sort_keys=True,
                                               separators=(",", ":")).encode()).hexdigest(),
        "additional_non_runtime_documents_allowed": True,
    }
