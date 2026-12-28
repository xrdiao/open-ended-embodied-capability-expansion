#!/usr/bin/env python3
"""Check historical and new Panda traces against the frozen acquisition."""
import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CAMERAS = {"agentview": "front_rgb", "robot0_eye_in_hand": "wrist_rgb"}
METHODS = {"V1": ("vla", None, 900), "R0": ("rua", 14, 900), "O3": ("peer", 14, 1800)}
PHYSICS = {"control_hz": 20, "mujoco_timestep_s": 0.002, "controller": "OSC_POSE", "warmup_steps": 10}


def load(path):
    return json.loads(path.read_text())


def verify(condition, message):
    if not condition:
        raise ValueError(message)


def compare_start(frozen, result):
    keys = ("suite", "task", "init_index", "seed", "host", "language", "physical_budget",
            "init_file_state_sha256", "fixed_state_sha256", "start_state_sha256",
            "initial_robot_state", "physics", "initial_images")
    for key in keys:
        verify(result[key] == frozen[key], f"start mismatch: {key}")


def verify_trajectory(path, result):
    with (path.parent / "trace.jsonl").open() as file:
        events = [json.loads(line) for line in file]
    controls = [event for event in events if event["event"] == "control"]
    verify(
        1 <= len(controls) == result["physical_steps"] <= result["physical_budget"]
        and [event["step"] for event in controls] == list(range(1, len(controls) + 1)),
        "control trace count or ordering mismatch",
    )
    verify(
        [event["success_predicate"] for event in controls] == [False] * (len(controls) - 1) + [result["success"]],
        "predicate trace mismatch",
    )
    verify(events[-1]["event"] == "result" and events[-1]["success"] == result["success"],
           "terminal trace mismatch")


def main():
    with (ROOT / "panda_cases.csv").open(newline="") as file:
        cases = list(csv.DictReader(file))
    frozen = {}
    for case in cases:
        path = ROOT / "panda-freeze" / f'{case["suite"]}-0-{case["init_index"]}' / "result.json"
        result = load(path)
        verify(result["status"] == "snapshot_verified" and result["physics"] == PHYSICS,
               f"invalid freeze {path}")
        verify(result["physical_budget"] == int(case["step_limit"])
               and result["seed"] == int(case["policy_seed"]), f"wrong budget or seed {path}")
        verify(load_initial_predicate(path) is False, f"initial predicate already true {path}")
        frozen[case["case_id"]] = result
    verify(len({row["start_state_sha256"] for row in frozen.values()}) == 10, "duplicate frozen starts")

    with (ROOT.parent / "historical.csv").open(newline="") as file:
        history = list(csv.DictReader(file))
    reuse = []
    expected_ids = {case["case_id"] for case in cases[:4]}
    verify(len(history) == 12 and {(row["case_id"], row["config"]) for row in history}
           == {(case, method) for case in expected_ids for method in METHODS}, "historical roster")
    for row in history:
        path = ROOT.parents[2] / row["result_path"]
        result = load(path)
        config = row["config"]
        verify(hashlib.sha256(path.read_bytes()).hexdigest() == row["result_sha256"], f"result digest {path}")
        compare_start(frozen[row["case_id"]], result)
        verify(result["status"] == "complete" and not result["smoke"], f"incomplete old result {path}")
        verify((result["method"], result["decision_budget"], result["wall_budget_s"]) == METHODS[config],
               f"method or budget mismatch {path}")
        verify(result["success"] == bool(int(row["success"]))
               and result["terminal_reason"] == row["terminal_reason"]
               and result["physical_steps"] == int(row["physical_steps"])
               and result["decisions"] == int(row["decisions"])
               and result["wall_seconds"] == float(row["wall_seconds"]), f"value mismatch {path}")
        for key in ("language", "fixed_state_sha256", "start_state_sha256"):
            verify(result[key] == row[key], f"historical {key} {path}")
        for camera, field in CAMERAS.items():
            verify(result["initial_images"][camera]["rgb_sha256"] == row[field], f"historical {field} {path}")
        verify_trajectory(path, result)
        reuse.append({"case_id": row["case_id"], "config": config, "success": result["success"],
                      "reason": result["terminal_reason"], "result_path": row["result_path"],
                      "result_sha256": row["result_sha256"], "status": "verified_reusable",
                      "primary_table": config != "O3"})
    print(json.dumps({"frozen_cases": frozen, "reused": reuse}, indent=2))


def load_initial_predicate(path):
    with (path.parent / "trace.jsonl").open() as file:
        return json.loads(next(file))["success_predicate"]


if __name__ == "__main__":
    main()
