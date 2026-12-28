#!/usr/bin/env python3
"""Manage this project's MuJoCo to ROS 2 bridges."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
from datetime import datetime, timezone

from ros_domain import DDS_OVERRIDES, choose_domain, runtime_env

ROOT = Path(__file__).resolve().parents[1]
def registered_drivers():
    return tuple(ROOT / 'infrastructure' / n for n in (
        'run_panda.py', 'run_go2.py', 'run_go2_follow.py', 'run_g1.py',
        'run_anymal.py', 'run_portfolio.py'))
RUNS = ROOT / "runs"


def read_json(path):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return None
    except (OSError, ValueError) as exc:
        return {"read_error": str(exc)}


def process(pid):
    try:
        base = Path("/proc") / str(int(pid))
        args = [p.decode() for p in (base / "cmdline").read_bytes().split(b"\0") if p]
        stat = (base / "stat").read_text().rsplit(")", 1)[1].split()
        if stat[0] == "Z":
            return None
        # Only recognize exact project driver paths, including relative invocations.
        candidates = set(registered_drivers())
        cwd = (base / "cwd").resolve()
        entry = next((arg for arg in args if arg.endswith(".py")), None)
        if entry is None or (cwd / entry).resolve() not in candidates:
            return None
        return {"pid": int(pid), "args": args, "start_ticks": stat[19]}
    except (OSError, ValueError, IndexError, UnicodeError):
        return None


def matching_process(launch, run_dir):
    item = process(launch.get("pid", 0))
    if not item or item["start_ticks"] != launch.get("pid_start_ticks"):
        return None
    args = item["args"]
    try:
        return item if args[args.index("--record-dir") + 1] == str(run_dir) else None
    except (ValueError, IndexError):
        return None


def status(run_dir):
    launch = read_json(run_dir / "launch.json") or {}
    return {"run": run_dir.name, "driver_alive": bool(matching_process(launch, run_dir)),
            "launch": launch, "driver_status": read_json(run_dir / "driver_status.json"),
            "evaluation": read_json(run_dir / "evaluation.json")}


def start(run_dir, model, evaluator, python, cameras, driver=None, *,
          driver_args=(), run_seconds=7200, child_env=None, preferred_domain=87):
    if os.environ.get("ROS_DISTRO") != "humble":
        raise RuntimeError("Source the local ROS 2 Humble setup before starting the bridge")
    for path in (python, driver, model, evaluator):
        if path is not None and not path.is_file():
            raise RuntimeError(f"Required path is missing: {path}")
    alive = [item for entry in Path("/proc").iterdir()
             if entry.name.isdigit() and (item := process(entry.name))]
    if alive:
        raise RuntimeError(f"Project driver already running: {[p['pid'] for p in alive]}")
    if driver.resolve() not in registered_drivers():
        raise RuntimeError(f"Unregistered project driver: {driver}")
    env = os.environ.copy() if child_env is None else child_env.copy()
    domain = choose_domain(preferred_domain, env.get("FRANKA_ROS_DOMAIN_ID"))
    for key in DDS_OVERRIDES:
        env.pop(key, None)
    env.update(runtime_env(domain))
    if env.get("OCE_PUBLIC_CONTROLLER") == "1" and env.get("OCE_PRIVATE_PRACTICE_NAMESPACE") != "1":
        env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    RUNS.mkdir(exist_ok=True)
    run_dir.mkdir()  # Exclusive creation: never overwrite a previous run.
    command = [str(python), str(driver), "--model", str(model),
               "--record-dir", str(run_dir), "--run-seconds", str(run_seconds), *driver_args]
    if evaluator is not None:
        command.extend(("--evaluator", str(evaluator)))
    if cameras is not None:
        command.extend(("--cameras", cameras))
    env.setdefault("MUJOCO_GL", "osmesa")
    env.update(ROS_LOG_DIR=str(run_dir / "roslog"), PYTHONUNBUFFERED="1")
    metadata = {"run": run_dir.name, "command": command,
                "started_at_utc": datetime.now(timezone.utc).isoformat(),
                "ros_domain_id": env["ROS_DOMAIN_ID"], "ros_localhost_only": env["ROS_LOCALHOST_ONLY"],
                "rmw_implementation": env["RMW_IMPLEMENTATION"],
                "private_practice_namespace": env.get("OCE_PRIVATE_PRACTICE_NAMESPACE") == "1",
                "model_sha256": hashlib.sha256(model.read_bytes()).hexdigest(),
                "driver_sha256": hashlib.sha256(driver.read_bytes()).hexdigest()}
    with (run_dir / "driver.log").open("xb") as log:
        child = subprocess.Popen(command, cwd=ROOT, env=env, stdin=subprocess.DEVNULL,
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    # /proc/cmdline can briefly precede the final exec image after Popen.
    deadline = time.monotonic() + 2.0
    item = process(child.pid)
    while item is None and child.poll() is None and time.monotonic() < deadline:
        time.sleep(0.01)
        item = process(child.pid)
    if item is None:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        raise RuntimeError("Driver exited or its process identity could not be captured; inspect driver.log")
    metadata.update(pid=child.pid, pid_start_ticks=item["start_ticks"] if item else None)
    with (run_dir / "launch.json").open("x") as out:
        json.dump(metadata, out, ensure_ascii=False, indent=2)
        out.write("\n")
    return {"started": True, "pid": child.pid, "run": run_dir.name, "ros_domain_id": domain,
            "note": "Process launched; inspect status and driver.log for readiness."}


def stop(run_dir):
    launch = read_json(run_dir / "launch.json") or {}
    item = matching_process(launch, run_dir)
    if not item:
        raise RuntimeError("No live process matching this run's PID, start time and exact driver command")
    # Recheck immediately before signalling; never signal an arbitrary saved PID.
    item = matching_process(launch, run_dir)
    if not item:
        raise RuntimeError("Driver exited or identity changed before stop")
    os.kill(item["pid"], signal.SIGINT)
    return {"stop_requested": True, "signal": "SIGINT", "pid": item["pid"], "run": run_dir.name}

