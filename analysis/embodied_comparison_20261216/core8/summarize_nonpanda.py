"""Verify and load other core8 task results from native and method evidence."""
import csv
import json
from pathlib import Path

HOST = "lihe-MS-7D94"
ARM = {"O1", "O2", "C1"}
CONFIG = {"model": "gpt-6.2-sol", "reasoningEffort": "high", "serviceTier": "default"}


def read(path):
    return json.loads(path.read_text())


def shown(root, file):
    return str(file.relative_to(root)) if file.is_relative_to(root) else str(file)


def resolve_nonpanda(root, task, case, method):
    group = "manip" if task in {"P08", "X02", "A05"} else "locomotion"
    branch = root / group
    imported = branch / "registered_results" / f"{task}-{case}-{method}.json"
    if imported.exists():
        record = read(imported)
        return {k: record[k] for k in ("status", "success", "evidence", "reason", "physical_steps", "wall_seconds")
                if k in record}
    if method not in ARM:
        table = branch / ("registered_results.csv" if group == "manip" else "baselines/formal-cases.csv")
        if not table.exists():
            return {"status": "pending"}
        numeric = f"{int(case.rsplit('-', 1)[-1]) + 1:02d}"
        with table.open(newline="") as source:
            matches = [entry for entry in csv.DictReader(source)
                       if entry["task"] == task and entry["method"] == method
                       and (entry.get("case_id") == case or entry.get("case") == numeric)]
        if not matches:
            return {"status": "pending"}
        if len(matches) != 1:
            raise ValueError("Duplicate worker registration.")
        row = matches[0]
        location = branch / row["evidence"] if row.get("evidence") else table
        reason = row.get("reason") or row.get("blocker")
        if row["status"] != "completed":
            status = "pending" if row["status"] in {"awaiting_gpu", "training", "running"} else row["status"]
            return {"status": status, "reason": reason, "evidence": shown(root, location)}
        result = read(location)
        if not read(branch / row["binding"])["verified"]:
            raise ValueError("Worker result is not bound to the frozen condition.")
        if result["success"] != bool(int(row["success"])) or result["steps"] != int(row["steps"]):
            raise ValueError("Worker result values disagree with the registration.")
        with (branch / row["trajectory"]).open() as trajectory:
            trace_steps = [json.loads(line)["step"] for line in trajectory]
        if trace_steps != list(range(result["steps"] + 1)):
            raise ValueError("Worker trajectory does not include every physical control step.")
        if result["steps"] == 0:
            return {"status": "started_without_control", "physical_steps": 0,
                    "evidence": shown(root, location),
                    "reason": reason or "Formal reset and submission occurred without physical control."}
        return {"status": "complete", "success": int(result["success"]), "physical_steps": result["steps"],
                "evidence": shown(root, location), "reason": reason}
    case_index = int(case.rsplit("-", 1)[-1])
    seat = root / "channel" / "seats" / f"{task.lower()}-{case_index}-{method.lower()}" / "private"
    if not seat.exists():
        return {"status": "pending"}
    outcome = None
    if group == "manip":
        outcome = seat / "plant" / "formal" / "result.json"
        if outcome.exists():
            binding = read(outcome.with_name("binding.json"))
            if not binding["verified"] or binding["case_id"] != case:
                raise ValueError("Formal manipulation initial state or first frame does not match.")
            result = read(outcome)
            score = result["success"]
            steps = result["steps"]
            reason = result["reason"]
            stage_status = "complete" if steps else "not_started"
        else:
            score = steps = reason = None
            stage_status = "not_started" if (seat / "broker-status.json").exists() else "running"
    else:
        linked = seat / "formal-evidence.json"
        if linked.exists():
            outcome = Path(read(linked)["path"]).resolve()
            base = (branch / "formal-runs" / task / method / f"{case_index + 1:02d}").resolve()
            if not outcome.is_relative_to(base):
                raise ValueError("Unexpected evidence path for this locomotion seat.")
            if not outcome.exists():
                return {"status": "running"}
            result = read(outcome)
            if result["case"] != f"{case_index + 1:02d}" or not result["formal"]:
                raise ValueError("Wrong locomotion result binding.")
            stage_status = "complete" if result["valid"] and result["started"] else "infrastructure_issue"
            score, reason, steps = result.get("success"), result.get("blocker", result.get("termination")), None
        else:
            score = steps = reason = None
            stage_status = "not_started" if (seat / "broker-status.json").exists() else "running"
    if stage_status == "running":
        return {"status": "running"}
    native_path = seat / "native.jsonl"
    if not native_path.exists():
        return {"status": "awaiting_native_receipt"}
    native = next((obj for obj in (json.loads(s) for s in native_path.read_text().splitlines())
                   if obj.get("event") == "native_thread"), None)
    if (native is None or native["host"] != HOST or native["returned"]["instructionSources"]
            or any(native["returned"][key] != val for key, val in CONFIG.items())):
        return {"status": "infrastructure_issue", "evidence": shown(root, native_path),
                "reason": "Native settings, identity, or isolation receipt does not match."}
    evidence = outcome if outcome is not None and outcome.exists() else seat / "broker-status.json"
    recovery = seat / "original-recovery.json"
    if stage_status == "not_started" and recovery.is_file():
        interruption = read(recovery)
        if interruption["formal_started"] or not interruption["same_native_seat"]:
            raise ValueError("Original delivery admission cannot be verified.")
        stage_status = "infrastructure_issue"
        reason = interruption["reason"]
        evidence = recovery
    output = {"status": stage_status, "evidence": shown(root, evidence), "reason": reason,
              "native_id": native["identity"]}
    if stage_status == "complete":
        output.update(success=int(score), physical_steps=steps)
    return output
