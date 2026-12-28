"""Freeze one task's five formal cases after independent practice validation."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys

import mujoco

from cases import PROJECT, ROOT, SCOUT, TASKS, generate, sha, write_json
from trial import source_env

NATIVE = {
    "T03": [PROJECT / "robots/portfolio" / name for name in
            ("wheel_server.py", "stretch_perception.py", "arm_server.py")],
    "Q03": [PROJECT / "infrastructure/go2_edu_sim" / name for name in
            ("bridge.py", "plant.py")] + [PROJECT / "infrastructure/go2_onboard_state_v2.py",
                                         PROJECT / "robots/go2/assets/go2_policy.onnx"],
    "H07": [SCOUT / "infrastructure" / name for name in ("run_g1.py", "g1_transfer_observation.py")]
           + sorted((SCOUT / "robots/g1/g1_sim").glob("*.py"))
           + [SCOUT / "robots/g1/.assets/velocity/policy.onnx",
              SCOUT / "robots/g1/.assets/velocity/deploy.yaml"],
}

CONTROL = {
    "T03": {"sensor": "360-ray physical LaserScan, encoder odometry, IMU and native ROS 2 state",
            "controller": "ROBOTIS Burger MuJoCo wheel bridge", "physics_hz": 500, "bridge_hz": 100,
            "predicate": "Visit all three aisle inspection zones, report the single blocked aisle, return to the duty zone at rest."},
    "Q03": {"sensor": "Go2 native 640x480 VideoClient JPEG, SDK2 LiDAR and native state",
            "controller": "Go2 EDU SDK2 simulator", "physics_hz": 500, "locomotion_policy_hz": 50,
            "predicate": "Exact three-entry mapping of observed equipment identifiers to full asset IDs."},
    "H07": {"sensor": "G1 head RGB-D, LiDAR and ROS 2/SDK2 onboard state",
            "controller": "G1 Dex3 MuJoCo SDK2 and ROS 2", "physics_hz": 500, "locomotion_policy_hz": 50,
            "predicate": "Original package fully contained and tray-supported, stationary and released for one second."},
}


def freeze_one(task):
    root = ROOT / "frozen" / task
    root.mkdir(parents=True, exist_ok=True)
    seal = root / "freeze.json"
    if seal.exists():
        print(f"{task} already frozen; {sha(seal)}  {seal}")
        return
    candidates = {}
    for number in range(1, 6):
        key = f"{number:02d}"
        case = root / key
        if not case.exists():
            generate(task, key, case)
        reset = case / "reset"
        if not (reset / "initial-receipt.json").exists():
            reset.mkdir(exist_ok=True)
            with (reset / "capture.log").open("a") as log:
                subprocess.run([sys.executable, "-B", str(ROOT / "driver.py"), str(case), str(reset),
                                "--capture-only"], env=source_env(task, reset), stdout=log,
                               stderr=subprocess.STDOUT, check=True)
        manifest = json.loads((case / "case.json").read_text())
        reset_state = json.loads((reset / "initial-state.json").read_text())
        if reset_state["time_s"] != 0 or reset_state["physics_step_s"] != .002:
            raise ValueError(f"Unexpected {task}/{key} native reset")
        case_files = {str(path.relative_to(case)): sha(path) for path in sorted(case.rglob("*"))
                      if path.is_file() and path.name != "capture.log"}
        candidates[key] = {"files": case_files, "read_only_dependencies": manifest["reference_sha256"]}
        print(f"{task}/{key} {case_files['reset/initial-state.json']} {case_files['reset/initial-frame.png']}",
              flush=True)
    if len({entry["files"]["reset/initial-state.json"] for entry in candidates.values()}) != 5:
        raise ValueError("Every official case needs a distinct native reset state")
    if len({entry["files"]["model.xml"] for entry in candidates.values()}) != 5:
        raise ValueError("Every official case needs a distinct model instance")
    runner_paths = [ROOT / name for name in ("cases.py", "driver.py", "trial.py", "freeze.py")]
    runner_paths += [PROJECT / "infrastructure/public_execution.py", *NATIVE[task]]
    write_json(seal, {
        "schema": 1, "task": task, "frozen_utc": datetime.now(timezone.utc).isoformat(),
        "mujoco": mujoco.__version__, "formal_count": 5,
        "control_and_delivery": CONTROL[task], "safety_is_process_only": True,
        "models_and_frames_are_research_only": True,
        "runner_files": {str(path): sha(path) for path in runner_paths},
        "cases": candidates,
    })
    print(f"{sha(seal)}  {seal}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=TASKS)
    freeze_one(parser.parse_args().task)
