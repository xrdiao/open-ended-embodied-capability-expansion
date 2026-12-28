#!/usr/bin/env python3
"""Build the live core8 ledger, matched tables and evidence-based denominators."""
import csv
from itertools import combinations
import json
from pathlib import Path

from verify_panda import compare_start, verify_trajectory
from summarize_nonpanda import resolve_nonpanda

ROOT = Path(__file__).resolve().parent
HOST = "sysu-System-Product-Name"
VALID = {"complete", "reused"}


def read(path):
    return json.loads(path.read_text())


def rows(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def write_csv(path, columns, records):
    staged = path.with_suffix(".tmp")
    with staged.open("w", newline="") as dest:
        writer = csv.DictWriter(dest, fieldnames=columns)
        writer.writeheader()
        writer.writerows(records)
    staged.replace(path)


def rel(path):
    return str(path.relative_to(ROOT)) if path.is_relative_to(ROOT) else str(path)


def resolve(seat, frozen, history):
    task, case, method = (seat[key] for key in ("task", "case_id", "method"))
    if (case, method) in history:
        return {"status": "reused", "success": int(history[case, method]["success"]),
                "evidence": history[case, method]["result_path"],
                "reason": history[case, method]["reason"]}
    if method == "TRAIN":
        return {"status": "needs_separate_training", "reason": "No native training path in the core protocol."}
    if task not in ("P01", "P02"):
        return resolve_nonpanda(ROOT, task, case, method)
    if method == "R1":
        return {"status": "missing_original_interface", "evidence": "R1_ORIGINAL.md",
                "reason": "Original JOINT_POSITION and ROS2 interface differs from frozen OSC_POSE."}
    index = int(case.rsplit("-", 1)[-1])
    world = frozen[case]
    folder = f'{world["suite"]}-0-{index}'
    if method in ("V1", "R0"):
        family = "vla" if method == "V1" else "rua"
        path = ROOT / "results" / family / folder / "result.json"
        if not path.exists():
            return {"status": "running" if path.parent.exists() else "pending"}
        result = read(path)
        if result["status"] != "complete":
            return {"status": "infrastructure_issue", "evidence": rel(path),
                    "reason": result.get("exception", result["status"]).splitlines()[-1]}
        compare_start(world, result)
        verify_trajectory(path, result)
        return {"status": "complete", "success": int(result["success"]), "evidence": rel(path),
                "reason": result["terminal_reason"], "physical_steps": result["physical_steps"],
                "wall_seconds": round(result["wall_seconds"], 3)}
    native_seat = ROOT / "channel" / "seats" / f"{task.lower()}-{index}-{method.lower()}"
    path = native_seat / "private" / "result.json"
    if not path.exists():
        return {"status": "running" if native_seat.exists() else "pending"}
    result = read(path)
    record = {"status": result["status"], "reason": result["reason"], "evidence": rel(path)}
    metadata = path.parent / "native.jsonl"
    if not metadata.exists():
        record.update(status="awaiting_native_receipt")
        return record
    events = [json.loads(line) for line in metadata.read_text().splitlines()]
    native = next((item for item in events if item["event"] == "native_thread"), None)
    if native is None or native["host"] != "lihe-MS-7D94":
        record.update(status="infrastructure_issue", reason="Missing verified lihe native identity.")
        return record
    expected = {"model": "gpt-6.2-sol", "reasoningEffort": "high", "serviceTier": "default"}
    if any(native["returned"].get(k) != v for k, v in expected.items()) or native["returned"]["instructionSources"]:
        record.update(status="infrastructure_issue", reason="Native configuration or workspace isolation mismatch.")
        return record
    record["native_id"] = native["identity"]
    if result["status"] != "complete":
        return record
    compare_start(world, result)
    trace = [json.loads(line) for line in (path.parent / "trajectory.jsonl").read_text().splitlines()]
    controls = [item for item in trace if item["event"] == "control" and item["stage"] == "formal"]
    assert len(controls) == result["physical_steps"], path
    assert [item["step"] for item in controls] == list(range(1, len(controls) + 1)), path
    assert not result["success"] or (controls and controls[-1]["success_predicate"]), path
    assert not any(item["success_predicate"] for item in controls[:-1]), path
    record.update(success=int(result["success"]), physical_steps=result["physical_steps"],
                  wall_seconds=round(result["elapsed_seconds"], 3))
    return record


def main():
    inputs = read(ROOT / "panda-pairing.json")
    history = {(r["case_id"], r["config"]): r for r in inputs["reused"]}
    ledger = []
    for seat in rows(ROOT / "seats.csv"):
        base = {column: seat[column] for column in ("task", "case_id", "method", "initial_status")}
        try:
            base.update(resolve(seat, inputs["frozen_cases"], history))
        except Exception as error:
            base.update(status="verification_error", reason=str(error))
        if base["status"] in VALID:
            base["sim_host"] = HOST
        ledger.append(base)
    cols = ["task", "case_id", "method", "initial_status", "status", "success", "physical_steps",
            "wall_seconds", "sim_host", "evidence", "reason", "native_id"]
    write_csv(ROOT / "ledger.csv", cols, ledger)
    history_only = [row for row in ledger if row["method"] == "O3"]
    write_csv(ROOT / "historical_o3.csv", cols, history_only)
    primary = [row for row in ledger if row["method"] not in {"O3", "TRAIN"}]
    methods = list(dict.fromkeys(row["method"] for row in primary))
    conditions = list(dict.fromkeys((row["task"], row["case_id"]) for row in primary))
    by_key = {(r["task"], r["case_id"], r["method"]): r for r in primary}
    wide = []
    for task, case in conditions:
        entry = {"task": task, "case_id": case}
        for method in methods:
            item = by_key.get((task, case, method))
            if item:
                score = str(item["success"]) if item["status"] in VALID else item["status"]
                entry[method] = " | ".join(filter(None, [score, item.get("evidence")]))
        wide.append(entry)
    write_csv(ROOT / "side_by_side.csv", ["task", "case_id", *methods], wide)

    summary = []
    matched = []
    for task in dict.fromkeys(r["task"] for r in primary):
        group = [r for r in primary if r["task"] == task]
        available = list(dict.fromkeys(r["method"] for r in group))
        scores = {}
        for method in available:
            pool = [r for r in group if r["method"] == method]
            valid = [r for r in pool if r["status"] in VALID]
            scores[method] = {r["case_id"]: int(r["success"]) for r in valid}
            summary.append({"task": task, "method": method, "planned": len(pool), "valid": len(valid),
                            "successes": sum(int(r["success"]) for r in valid),
                            "pending": sum(r["status"] in {"pending", "running", "awaiting_native_receipt"} for r in pool),
                            "other": len(pool) - len(valid) - sum(r["status"] in {"pending", "running", "awaiting_native_receipt"} for r in pool)})
        for first, second in combinations(available, 2):
            overlap = sorted(scores[first].keys() & scores[second].keys())
            deltas = [scores[first][key] - scores[second][key] for key in overlap]
            matched.append({"task": task, "first": first, "second": second, "common": len(overlap),
                            "first_only_success": deltas.count(1), "second_only_success": deltas.count(-1),
                            "ties": deltas.count(0), "cases": " ".join(overlap)})
    write_csv(ROOT / "denominators.csv", ["task", "method", "planned", "valid", "successes", "pending", "other"], summary)
    write_csv(ROOT / "paired_comparisons.csv",
              ["task", "first", "second", "common", "first_only_success", "second_only_success", "ties", "cases"], matched)
    print(json.dumps({"planned": len(primary), "valid": sum(r["status"] in VALID for r in primary),
                      "conditions": len(conditions), "verified_historical_o3": len(history_only)}, ensure_ascii=False))


if __name__ == "__main__":
    main()
