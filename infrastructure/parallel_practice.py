"""Supervisor-provisioned practice snapshots with separate ROS/DDS.

No private formal scene, evaluator manifest, run history or prior task
workspace is copied. Only the trusted outer launcher sees driver code.
Candidate snapshots are not a second authoritative skills library.
"""
from __future__ import annotations
import argparse
import fcntl
import json
from pathlib import Path
import shutil
import subprocess
import sys
import task
from public_execution import base_command, runtime_prefix

ROOT = Path(__file__).resolve().parents[1]
INSTANCES = ROOT / ".practice_instances"

def instance_path(name):
    return INSTANCES / task.identifier(name)

def prepare(args):
    ws, meta, runs = task.bound(args.workspace)
    # Share the normal task launcher lock, so allocation and main launches
    # cannot race. Actual worker runs use independent instance locks.
    task.manager.RUNS.mkdir(exist_ok=True)
    with (task.manager.RUNS / ".launch.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        status = task.status(runs, meta["budget"])
        counts, reserved, budget = status["counts"], status["parallel_reserved"], meta["budget"]
        if (counts["practice_runs"] + reserved["runs"] + args.runs > budget["practice_runs"]
            or counts["practice_reserved_seconds"] + reserved["seconds"] + args.seconds > budget["practice_seconds"]
            or args.max_seconds > budget["practice_max_seconds"]):
            raise RuntimeError("Parallel practice allocation exceeds the source task's remaining budget")
        return prepare_snapshot(args, ws, meta)

def prepare_snapshot(args, ws, meta):
    if not 0 < args.max_seconds <= args.seconds or args.runs < 1:
        raise ValueError("Explicit positive practice allocation required")
    base = instance_path(args.instance)
    base.mkdir(parents=True, exist_ok=False)
    project = base / "project"
    project.mkdir()
    (project / "tasks").mkdir()
    try:
        for folder in ("robots", "skills", "artifact_store", "infrastructure"):
            shutil.copytree(ROOT / folder, project / folder, symlinks=True,
                            ignore=shutil.ignore_patterns(".git", "__pycache__", "*.pyc"))
        for p in project.rglob("*"):
            if p.is_symlink() and not p.resolve().is_relative_to(project):
                raise ValueError("Public snapshot symlink escapes: " + str(p))
        shutil.copy2(ROOT / "infrastructure/public_env.sh", project / "env.sh")
        runtime = project / ".runtime/bin"
        runtime.mkdir(parents=True)
        (runtime / "python").symlink_to(runtime_prefix() / "bin/python")
        command = [sys.executable, "-B", str(project / "infrastructure/task.py"),
                   "prepare", "--robot", meta["robot"], "--task-id", meta["task_id"],
                   "--goal", (ws / "TASK.txt").read_text().strip(),
                   "--formal-runs", "1", "--formal-seconds", "1",
                   "--practice-runs", str(args.runs), "--practice-seconds", str(args.seconds),
                   "--practice-max-seconds", str(args.max_seconds)]
        info = json.loads(subprocess.check_output(command, cwd=project, text=True))
        record = {"instance": args.instance, "project": str(project),
                  "workspace": info["workspace"], "source_task": meta["task_id"],
                  "robot": meta["robot"], "practice_runs": args.runs,
                  "practice_seconds": args.seconds, "practice_max_seconds": args.max_seconds,
                  "mode": "public_practice_only", "authoritative_library": False}
        (base / "manifest.json").write_text(json.dumps(record, indent=2) + "\n")
        return record
    except BaseException:
        (base / "prepare_failed").touch()
        raise

def run(args):
    base = instance_path(args.instance)
    info = json.loads((base / "manifest.json").read_text())
    project = (base / "project").resolve()
    ws = Path(info["workspace"]).resolve()
    if project != Path(info["project"]) or ws.parent.parent != project / "workspaces":
        raise ValueError("Practice instance identity mismatch")
    argv = args.program[1:] if args.program[:1] == ["--"] else args.program
    if not argv or not 0 < args.seconds <= info["practice_max_seconds"]:
        raise ValueError("Program and explicit in-budget duration required")
    cmd = base_command(runtime_prefix(), private_network=True, gpu=True)
    cmd += ["--setenv", "OCE_PRIVATE_PRACTICE_NAMESPACE", "1",
            "--bind", str(project), str(project), "--chdir", str(ws),
            "--", "/bin/bash", "-c", 'source ./env.sh || exit 1; exec "$@"',
            "practice-launcher", str(project / ".runtime/bin/python"), "-B",
            str(project / "infrastructure/task.py"), "execute", "--isolated",
            "--workspace", str(ws), "--practice", "--seconds", str(args.seconds)]
    if args.model:
        cmd += ["--model", args.model]
    if args.gpu:
        cmd += ["--gpu"]
    cmd += ["--", *argv]
    with (base / ".session.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return subprocess.call(cmd)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest="action", required=True)
    a = sub.add_parser("prepare")
    a.add_argument("--workspace", required=True)
    a.add_argument("--instance", required=True)
    a.add_argument("--runs", type=int, required=True)
    a.add_argument("--seconds", type=int, required=True)
    a.add_argument("--max-seconds", type=int, required=True)
    a = sub.add_parser("run")
    a.add_argument("--instance", required=True)
    a.add_argument("--seconds", type=float, required=True)
    a.add_argument("--model")
    a.add_argument("--gpu", action="store_true")
    a.add_argument("program", nargs=argparse.REMAINDER)
    args = p.parse_args()
    if args.action == "prepare":
        print(json.dumps(prepare(args), indent=2))
    else:
        raise SystemExit(run(args))

if __name__ == "__main__":
    main()
