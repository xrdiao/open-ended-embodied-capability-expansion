#!/usr/bin/env python3
"""Snapshot byte content, relative links, and executable bits without following links."""
import hashlib
import json
from pathlib import Path
import stat
import sys

def snapshot(root):
    result = {}
    for p in sorted(root.rglob("*")):
        st = p.lstat()
        name = p.relative_to(root).as_posix()
        if p.is_symlink():
            link = p.readlink().as_posix()
            assert (p.parent / link).resolve().is_relative_to(root), p
            result[name] = {"link": link}
        elif p.is_file():
            result[name] = {"sha256": hashlib.sha256(p.read_bytes()).hexdigest(),
                            "executable": bool(st.st_mode & stat.S_IXUSR)}
        elif p.is_dir():
            result[name] = {"directory": True}
        else:
            raise ValueError(str(p))
    return result

groups, seats = (Path(arg).resolve() for arg in sys.argv[1:])
templates = {g: snapshot(groups / g) for g in ("A0", "A1", "A2")}
for p in sorted(seats.iterdir()):
    if p.is_dir():
        assert snapshot(p) == templates[p.name[:2].upper()], p
assert set(templates["A0"]) == {"TASK.txt"}
assert set(templates["A1"]) == {"TASK.txt", "META_SKILL.md"}
assert templates["A2"]["skills/autonomous-robot-task-execution/SKILL.md"] == templates["A1"]["META_SKILL.md"]
assert not any("fr3-garment" in key or "GAPS.jsonl" in key for key in templates["A2"])
assert all(templates[g]["TASK.txt"] == templates["A0"]["TASK.txt"] for g in templates)
print(json.dumps(templates, ensure_ascii=False, sort_keys=True, indent=2))
