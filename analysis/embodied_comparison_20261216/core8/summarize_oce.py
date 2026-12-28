#!/usr/bin/env python3
"""Reconcile only the original core8 O1/O2 seats and physical denominators."""
import argparse
import csv
from io import StringIO
import json
import math
from pathlib import Path
import statistics
import subprocess
import sys
from tempfile import NamedTemporaryFile

from summarize_core8 import resolve, rows


ROOT = Path(__file__).resolve().parent
METHODS = ("O1", "O2")
TASKS = {"P01", "P02", "P08", "X02", "A05", "T03", "Q03", "H07"}
VALID = {"delivered", "delivery_failure"}


def read(path):
    return json.loads(path.read_text()) if path.is_file() else None


def write_atomic(path, content):
    with NamedTemporaryFile("wb", dir=path.parent, delete=False) as stage:
        stage.write(content)
    Path(stage.name).replace(path)


def classify(entry, frozen, active):
    task, case, method = (entry[key] for key in ("task", "case_id", "method"))
    index = int(case.rsplit("-", 1)[-1])
    seat = f"{task.lower()}-{index}-{method.lower()}"
    folder = ROOT / "channel" / "seats" / seat
    private = folder / "private"
    native_terminal = read(private / "terminal.json")
    broker = read(private / "broker-status.json") or {}
    panda_result = read(private / "result.json") or {}
    formal_plant = private / "plant" / "formal"
    formal = (formal_plant.is_dir() or (private / "formal-evidence.json").is_file()
              or panda_result.get("status") == "complete")
    row = {
        "task": task, "case_id": case, "method": method, "seat": seat,
        "formal_entered": int(formal), "native_terminal": (native_terminal or {}).get("status", ""),
        "broker_reason": broker.get("reason", panda_result.get("reason", "")),
        "recovered_closure": int(any((private / item).exists() for item in (
            "late-close-recovery.json", "original-recovery.json", "relay-closures"
        ))),
    }
    if seat in active:
        return row | {"status": "active", "reason": "Original seat still occupies an admission slot."}
    if not folder.exists():
        return row | {"status": "undispatched"}
    interruption = read(private / "controller-interruption.json")
    if (interruption and interruption.get("seat") == seat
            and interruption.get("verified_broker_absent") is True
            and interruption.get("original_request_in_sysu_inbox") is False
            and interruption.get("reason") == "controller_cancelled_during_original_wall_budget"
            and panda_result.get("reason") == "wall_budget"):
        return row | {
            "status": "infrastructure_missing",
            "physical_steps": panda_result.get("physical_steps", ""),
            "evidence": str((private / "result.json").relative_to(ROOT)),
            "reason": "Original controller was cancelled while the native call was waiting; the simulator expired independently.",
        }
    if native_terminal is None:
        return row | {"status": "infrastructure_missing", "reason": "Original native terminal receipt is missing."}

    try:
        evaluated = resolve(entry, frozen, {})
    except (AssertionError, OSError, TypeError, ValueError, KeyError) as error:
        return row | {"status": "infrastructure_missing", "reason": f"Original evidence verification failed: {error}"}
    row.update({key: evaluated[key] for key in ("evidence", "native_id", "physical_steps") if key in evaluated})
    if evaluated["status"] == "complete" and evaluated.get("success") in (0, 1):
        return row | {
            "status": "delivered" if evaluated["success"] else "delivery_failure",
            "success": evaluated["success"], "reason": evaluated.get("reason") or "",
        }
    if not formal and evaluated["status"] == "not_started":
        if broker.get("reason") in {"wall_budget", "solver_ended"} or panda_result.get("status") == "not_started":
            return row | {"status": "not_entered_formal", "reason": "Original seat closed before formal entry."}
    if formal and evaluated["status"] == "not_started" and (formal_plant / "result.json").is_file():
        return row | {"status": "formal_unscorable", "reason": "Formal evidence did not satisfy the existing scoring criteria."}
    if formal and not (formal_plant / "result.json").is_file() and (formal_plant / "binding.json").is_file():
        return row | {"status": "infrastructure_missing", "reason": "Verified formal binding exists without a final physical result."}
    return row | {
        "status": "infrastructure_missing",
        "reason": evaluated.get("reason") or "Original trial has no verified scorable endpoint.",
    }


def counts(records):
    bucket = {status: sum(r["status"] == status for r in records) for status in (
        "delivered", "delivery_failure", "not_entered_formal", "infrastructure_missing",
        "formal_unscorable", "active", "undispatched"
    )}
    return {"planned": len(records), "valid": sum(bucket[k] for k in VALID), **bucket}


def csv_bytes(records, columns, end="\n"):
    stream = StringIO()
    writer = csv.DictWriter(stream, fieldnames=columns, lineterminator=end)
    writer.writeheader()
    writer.writerows({key: row.get(key, "") for key in columns} for row in records)
    return stream.getvalue().encode()


def patch_main_denominators(path, groups):
    # Preserve every out-of-scope row, its order, and its original line ending.
    lines = path.read_bytes().splitlines(keepends=True)
    values = {(r["task"], r["method"]): r for r in groups}
    replaced = set()
    for index, raw in enumerate(lines[1:], 1):
        item = next(csv.reader([raw.decode().rstrip("\r\n")]))
        key = tuple(item[:2])
        if key not in values:
            continue
        task, method = key
        r = values[key]
        pending = r["active"] + r["undispatched"]
        out = [task, method, r["planned"], r["valid"], r["delivered"], pending,
               r["planned"] - r["valid"] - pending]
        end = b"\r\n" if raw.endswith(b"\r\n") else b"\n" if raw.endswith(b"\n") else b""
        lines[index] = ",".join(map(str, out)).encode() + end
        if key in replaced:
            raise ValueError(f"Duplicate primary denominator row: {key}")
        replaced.add(key)
    if replaced != set(values):
        raise ValueError("Primary table does not have exactly the original OCE groups.")
    write_atomic(path, b"".join(lines))


def duration_basis(records):
    samples = []
    for row in records:
        terminal = read(ROOT / "channel" / "seats" / row["seat"] / "private" / "terminal.json")
        seconds = (terminal or {}).get("total_seconds")
        if (terminal or {}).get("status") == "completed" and isinstance(seconds, (int, float)) and seconds > 0:
            samples.append(seconds)
    if not samples:
        return {"completed_timed_n": 0}
    samples.sort()
    pending = sum(row["status"] == "undispatched" for row in records)
    waves = math.ceil(pending / 4)
    median = statistics.median(samples)
    upper = samples[math.ceil(len(samples) * .75) - 1]
    return {
        "completed_timed_n": len(samples), "median_session_minutes": round(median / 60, 1),
        "p75_session_minutes": round(upper / 60, 1), "full_capacity_waves": waves,
        "estimated_hours_at_sustained_four": [round(waves * seconds / 3600, 1) for seconds in (median, upper)],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    active = json.loads(subprocess.check_output(
        [sys.executable, "-B", "channel/impl/seat_admission.py", "--inventory"], cwd=ROOT, text=True
    ))["active"]
    frozen = read(ROOT / "panda-pairing.json")["frozen_cases"]
    plan = [r for r in rows(ROOT / "seats.csv") if r["method"] in METHODS and r["task"] in TASKS]
    if len(plan) != 80 or len({(r["task"],r["case_id"],r["method"]) for r in plan}) != 80:
        raise ValueError("Expected 80 unique registered OCE rows.")
    records = [classify(r, frozen, active) for r in plan]
    groups = [{"task": t, "method": m, **counts([r for r in records if (r["task"], r["method"]) == (t, m)])}
              for t in sorted(TASKS) for m in METHODS]
    rollup = {
        "combined": counts(records), "by_method": {m: counts([r for r in records if r["method"] == m]) for m in METHODS},
        "duration": duration_basis(records),
    }
    if args.write:
        patch_main_denominators(ROOT / "denominators.csv", groups)
        columns = ["task", "case_id", "method", "seat", "status", "formal_entered", "success", "physical_steps",
                   "native_terminal", "broker_reason", "recovered_closure", "evidence", "native_id", "reason"]
        write_atomic(ROOT / "oce_seats.csv", csv_bytes(records, columns))
        write_atomic(ROOT / "oce_denominators.csv", csv_bytes(groups, list(groups[0])))
    print(json.dumps(rollup, ensure_ascii=False))


if __name__ == "__main__":
    main()
