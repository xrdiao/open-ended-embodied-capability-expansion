#!/usr/bin/env python3
"""Verify and pair formal deliveries in the scoped core8 O1/O2 ledger."""
import csv
import hashlib
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile


ROOT = Path(__file__).resolve().parent
NATIVE_HOST = "lihe-MS-7D94"
MODEL = {"model": "gpt-6.2-sol", "reasoningEffort": "high", "serviceTier": "default"}
ELIGIBLE = {"delivered", "delivery_failure"}


def data(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def trajectory(path):
    with path.open() as source:
        return [json.loads(line) for line in source]


def native_identity(folder):
    event = next(line for line in trajectory(folder / "native.jsonl")
                 if line["event"] == "native_thread")
    returned = event["returned"]
    if (event["host"] != NATIVE_HOST or returned.get("cwd") != "/scene"
            or returned.get("instructionSources") != []
            or any(returned.get(key) != value for key, value in MODEL.items())):
        raise ValueError(f"Native configuration or isolation differs: {folder}")
    return event["identity"]


def delivery_evidence(row, folder):
    task = row["task"]
    if task in {"P01", "P02"}:
        outcome = data(folder / "result.json")
        formal = [event for event in trajectory(folder / "trajectory.jsonl")
                  if event.get("event") == "control" and event.get("stage") == "formal"]
        if len(formal) != outcome["physical_steps"] or int(outcome["success"]) != int(row["success"]):
            raise ValueError(f"Panda final trajectory or scoring differs: {folder}")
        return
    if task in {"P08", "X02", "A05"}:
        formal = folder / "plant/formal"
        binding = data(formal / "binding.json")
        outcome = data(formal / "result.json")
        trace = trajectory(formal / "trajectory.jsonl")
        if (not binding["verified"] or binding["case_id"] != row["case_id"]
                or not binding["first_frame_rgb_verified"]
                or [sample["step"] for sample in trace] != list(range(outcome["steps"] + 1))
                or int(outcome["success"]) != int(row["success"])):
            raise ValueError(f"Manipulation binding, trajectory or scoring differs: {folder}")
        return
    outcome_path = Path(data(folder / "formal-evidence.json")["path"]).resolve()
    if not outcome_path.is_relative_to(ROOT / "locomotion/formal-runs" / task / row["method"]):
        raise ValueError(f"Wrong locomotion evidence path: {folder}")
    outcome = data(outcome_path)
    number = f"{int(row['case_id'].rsplit('-',1)[-1]) + 1:02d}"
    frozen = data(ROOT / "locomotion/frozen" / task / "freeze.json")["cases"][number]["files"]
    formal = outcome_path.parent
    for name in ("initial-receipt.json", "initial-state.json", "initial-frame.png"):
        if digest(formal / name) != frozen["reset/" + name]:
            raise ValueError(f"Locomotion frozen reset digest differs: {formal / name}")
    samples = [sample["time_s"] for sample in trajectory(formal / "trajectory.jsonl")]
    if (outcome["case"] != number or not all(outcome[k] for k in ("valid","formal","started"))
            or int(outcome["success"]) != int(row["success"])
            or len(samples) < 2 or any(not math.isfinite(t) for t in samples)
            or samples[0] != 0 or samples[-1] <= 0
            or any(a > b for a,b in zip(samples,samples[1:]))):
        raise ValueError(f"Locomotion trace or scoring differs: {folder}")


def main():
    with (ROOT / "oce_seats.csv").open(newline="") as source:
        rows = list(csv.DictReader(source))
    if len(rows) != 80 or {row["method"] for row in rows} != {"O1","O2"}:
        raise ValueError("Expected the original 80-row OCE plan.")
    by_case = {}
    identities = set()
    validated = 0
    for row in rows:
        folder = ROOT / "channel/seats" / row["seat"] / "private"
        attestation = ""
        if (folder / "native.jsonl").is_file():
            identity = native_identity(folder)
            if identity in identities:
                raise ValueError(f"Native conversation reused: {row['seat']}")
            identities.add(identity)
            attestation = identity
        if row["status"] in ELIGIBLE:
            if attestation != row["native_id"] or not attestation:
                raise ValueError(f"Missing original native binding: {row['seat']}")
            delivery_evidence(row, folder)
            validated += 1
        arms = by_case.setdefault((row["task"],row["case_id"]),{})
        if row["method"] in arms:
            raise ValueError(f"Duplicated condition: {row['seat']}")
        arms[row["method"]] = row
    if len(by_case) != 40:
        raise ValueError("Expected five frozen initial states of each of eight tasks.")
    result = []
    for (task,case),arms in sorted(by_case.items()):
        o1,o2=arms["O1"],arms["O2"]
        paired = o1["status"] in ELIGIBLE and o2["status"] in ELIGIBLE
        result.append({"task":task,"case_id":case,"o1_status":o1["status"],"o2_status":o2["status"],
                       "o1_success":o1["success"],"o2_success":o2["success"],"paired_valid":int(paired)})
    with NamedTemporaryFile("w", dir=ROOT, delete=False, newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(result[0]))
        writer.writeheader()
        writer.writerows(result)
    Path(file.name).replace(ROOT/"oce_pairs.csv")
    paired=[row for row in result if row["paired_valid"]]
    print(json.dumps({"valid_artifacts_verified":validated,"distinct_archived_native_threads":len(identities),
                      "paired_valid":len(paired),"o1_paired_delivered":sum(int(p["o1_success"]) for p in paired),
                      "o2_paired_delivered":sum(int(p["o2_success"]) for p in paired)}))


if __name__=="__main__":
    main()
