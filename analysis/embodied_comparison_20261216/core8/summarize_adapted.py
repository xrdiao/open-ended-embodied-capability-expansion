#!/usr/bin/env python3
"""Audit the explicitly registered same-task compatibility runs."""
import csv
import json
from pathlib import Path

from summarize_core8 import write_csv
from summarize_nonpanda import resolve_nonpanda

ROOT = Path(__file__).resolve().parent


def table(path):
    with path.open(newline="") as source:
        return list(csv.DictReader(source))


def rosclaw_records():
    rows = []
    tables = (("formal-cases-m1-compat.csv", "T03"), ("formal-cases-q03-m1-compat.csv", "Q03"))
    for filename, task in tables:
        table_path = ROOT / "locomotion/baselines" / filename
        if not table_path.is_file():
            continue
        for row in table(table_path):
            if row["task"] != task:
                raise ValueError(f"Unexpected task in {table_path}: {row['task']}")
            rows.append(rosclaw_record(row))
    return rows


def rosclaw_record(row):
    status = "complete" if row["status"] == "valid" and row["valid"] == "1" else row["status"]
    position = int(row["case"]) - 1
    evidence = ROOT / "locomotion" / row["evidence"]
    record = {"task": row["task"], "case_id": f'{row["task"]}-{position}', "method": "M1-compat",
              "status": status, "started": int(row.get("started", "0")),
              "evidence": str(evidence.relative_to(ROOT)),
              "reason": row.get("blocker") or row.get("termination"), "sim_seconds": row.get("sim_seconds"),
              "native_id": row.get("native_thread_id")}
    if status != "complete":
        return record

    try:
        if not (evidence / "trajectory.jsonl").is_file() or not row["native_thread_id"]:
            raise ValueError("Missing native thread or physical trajectory.")
        result = json.loads((evidence / "trial.json").read_text())
        if (not result["valid"] or not result["formal"] or result["case"] != row["case"]
                or result["success"] != bool(int(row["success"]))):
            raise ValueError("Outcome does not match its evidence.")
        if row["task"] == "Q03":
            host = json.loads((evidence / "run-host.json").read_text())
            bindings = {"frozen_sha256": "freeze_sha256", "native_thread_id": "native_thread_id",
                        "native_turn_id": "native_turn_id"}
            for host_key, index_key in bindings.items():
                if host.get(host_key) != row.get(index_key):
                    raise ValueError(f"Q03 host receipt disagrees on {host_key}.")
            proof = (ROOT / "locomotion" / host["cross_host_receipt"]).resolve()
            if host["host"] != "lihe-MS-7D94" or not proof.is_relative_to(ROOT) or not proof.is_file():
                raise ValueError("Missing verified Q03 lihe host or cross-host evidence.")
            record["sim_host"] = host["host"]
            record["cross_host_receipt"] = str(proof.relative_to(ROOT))
        else:
            record["sim_host"] = "sysu-System-Product-Name"
        record["success"] = int(result["success"])
    except (OSError, ValueError, KeyError) as error:
        record.update(status="verification_error", reason=str(error))
    return record


def code_policy_records():
    records = []
    path = ROOT / "manip" / "registered_results.csv"
    if not path.is_file():
        return records
    for row in table(path):
        if row["method"] != "C2-compat":
            continue
        task, case, method = (row[key] for key in ("task", "case_id", "method"))
        link = resolve_nonpanda(ROOT, task, case, method)
        source = ROOT / "manip" / row["evidence"] if row.get("evidence") else None
        binding = source.with_name("binding.json") if source is not None else None
        if row.get("binding"):
            binding = ROOT / "manip" / row["binding"]
        started = int(binding is not None and binding.is_file()
                      and bool(json.loads(binding.read_text()).get("verified")))
        records.append({"task": task, "case_id": case, "method": method, "started": started,
                        "sim_host": "sysu-System-Product-Name" if started else "", **link})
    return records


def main():
    rows = code_policy_records() + rosclaw_records()
    write_csv(ROOT / "adapted_results.csv",
              ["task", "case_id", "method", "status", "started", "success", "physical_steps",
               "sim_seconds", "sim_host", "cross_host_receipt", "evidence", "reason", "native_id"], rows)
    summary = []
    for task, method in sorted({(row["task"], row["method"]) for row in rows}):
        available = [r for r in rows if (r["task"], r["method"]) == (task, method)]
        valid = [r for r in available if r["status"] == "complete"]
        summary.append({"task": task, "method": method, "planned": len(available),
                        "started": sum(r["started"] for r in available), "valid": len(valid),
                        "successes": sum(r.get("success") == 1 for r in valid)})
    write_csv(ROOT / "adapted_denominators.csv",
              ["task", "method", "planned", "started", "valid", "successes"], summary)


if __name__ == "__main__":
    main()
