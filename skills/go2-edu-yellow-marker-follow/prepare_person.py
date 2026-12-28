#!/usr/bin/env python3
"""Materialize the retained Go2 person-follow controller and its verified files."""

import argparse
import hashlib
import json
from pathlib import Path
import shutil


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    skill = Path(__file__).resolve().parent
    manifest = json.loads((skill / "ARTIFACTS.json").read_text())
    source = skill / manifest["entry"]
    store = skill.parent.parent / "artifact_store" / "sha256"
    payload = [(source, source.name, manifest["controller_sha256"])]
    payload.extend((store / item["sha256"], item["path"], item["sha256"])
                   for item in manifest["artifacts"])
    for original, _, checksum in payload:
        if digest(original) != checksum:
            raise SystemExit(f"SHA-256 mismatch: {original}")
    args.destination.mkdir(parents=True, exist_ok=True)
    for original, relative_path, _ in payload:
        destination = args.destination / relative_path
        destination.parent.mkdir(parents=True, exist_ok=True)
        if destination.exists():
            if digest(destination) != digest(original):
                raise SystemExit(f"Conflicting file: {destination}")
        else:
            shutil.copy2(original, destination)
    (args.destination / source.name).chmod(0o755)


if __name__ == "__main__":
    main()
