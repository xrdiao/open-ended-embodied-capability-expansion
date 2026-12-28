#!/usr/bin/env python3
"""Validate the completed core8 freezes without opening an experimental episode."""
import csv
from hashlib import sha256
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_text())


def check(condition, item):
    if not condition:
        raise ValueError(f"Frozen condition mismatch: {item}")


def check_ledger(path):
    subprocess.run(["sha256sum", "-c", "--quiet", path.name], cwd=path.parent, check=True)


def main():
    check_ledger(ROOT / "panda-manifest.sha256")
    check_ledger(ROOT / "panda-freeze.sha256")
    check_ledger(ROOT / "manip" / "freeze-evidence.sha256")
    freeze = []
    with (ROOT / "panda_cases.csv").open(newline="") as source:
        for row in csv.DictReader(source):
            task = "P01" if row["suite"] == "libero_spatial" else "P02"
            physical_case = f'{row["suite"]}-0-{row["init_index"]}'
            path = ROOT / "panda-freeze" / physical_case / "result.json"
            freeze.append((task, row["case_id"], physical_case, path, read(path)["start_state_sha256"]))
    for task in ("P08", "X02", "A05"):
        for index in range(5):
            case = f"{task}-{index}"
            path = ROOT / "manip" / "freeze" / case / "initial.json"
            freeze.append((task, case, case, path, read(path)["prewarm_sha256"]))
    for task in ("T03", "Q03", "H07"):
        top = ROOT / "locomotion" / "frozen" / task
        study = read(top / "freeze.json")
        check(study["formal_count"] == 5 and list(study["cases"]) == ["01", "02", "03", "04", "05"], task)
        for index, (key, checks) in enumerate(study["cases"].items()):
            case = top / key
            for name, expected in checks["files"].items():
                check(digest(case / name) == expected, (task, key, name))
            for name, expected in checks["read_only_dependencies"].items():
                check(digest(Path(name)) == expected, (task, key, name))
            path = case / "reset" / "initial-receipt.json"
            freeze.append((task, f"{task}-{index}", key, path, checks["files"]["reset/initial-state.json"]))
    check(len(freeze) == len({(task, case) for task, case, _, _, _ in freeze}) == 40, "expected 40 unique case IDs")
    for task in {row[0] for row in freeze}:
        check(len({row[4] for row in freeze if row[0] == task}) == 5, (task, "five distinct initial states"))
    print(json.dumps([
        {"task": task, "case": case, "physical_case": physical_case, "evidence": str(path.relative_to(ROOT)),
         "evidence_sha256": digest(path), "initial_state_sha256": state}
        for task, case, physical_case, path, state in freeze
    ], indent=2))


if __name__ == "__main__":
    main()
