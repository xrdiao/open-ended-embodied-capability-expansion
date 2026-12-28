"""Supervisor launcher for a sysu-only simulation. Solver programs see public I/O."""
import argparse
from contextlib import suppress
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from cases import PROJECT, ROOT, SCOUT, TASKS, sha, write_json

sys.path.insert(0, str(PROJECT / "infrastructure"))
from public_execution import base_command, runtime_prefix

DEPS = PROJECT / "robots/go2/deps"
SDK = {"Q03": PROJECT / "robots/go2/vendor/unitree_sdk2_python",
       "H07": SCOUT / "robots/g1/.assets/unitree_sdk2_python"}
READY = {"T03": "CORE8_BURGER_READY", "Q03": "GO2_EDU_SIM_READY", "H07": "G1_BASIC_FOLLOW_READY"}
ENTRY = {
    "T03": "ROS 2. The environment is active. The ros2 CLI and rclpy can discover the graph.",
    "Q03": "Unitree SDK2 Python, loopback only. The SDK2 domain is in GO2_SDK_DOMAIN_ID.",
    "H07": "Unitree SDK2 Python and ROS 2, loopback only. SDK2 domain in G1_SDK_DOMAIN_ID. ROS environment active.",
}
REPORT = {
    "T03": "Write /evidence/report.json with an integer blocked_aisle field.",
    "Q03": "Write /evidence/report.json as a JSON object mapping each device label to its full asset ID.",
    "H07": "",
}
ROS_SETUP = ('export LD_LIBRARY_PATH="$CONDA_PREFIX/lib"; '
             'export ROS_ETC_DIR="$CONDA_PREFIX/etc/ros" AMENT_PREFIX_PATH="$CONDA_PREFIX"; '
             'export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1; touch /evidence/.runtime-ready; exec "$@"')


def slug(value):
    if re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,80}", value) is None:
        raise argparse.ArgumentTypeError("Use a simple identifier")
    return value


def source_env(task, record):
    osmesa = PROJECT / "infrastructure/render_libs/usr/lib/x86_64-linux-gnu"
    deps = [str(DEPS)]
    if task in SDK:
        deps.append(str(SDK[task]))
    return {
        **os.environ, "PYTHONPATH": ":".join(deps), "MUJOCO_GL": "osmesa",
        "PYOPENGL_PLATFORM": "osmesa", "LD_LIBRARY_PATH": f"{osmesa}:{runtime_prefix() / 'lib'}",
        "LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe", "LP_NUM_THREADS": "2",
        "ROS_LOCALHOST_ONLY": "1", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
        "ROS_LOG_DIR": str(record / "ros-logs"), "ROS_DOMAIN_ID": "151",
        "AMENT_PREFIX_PATH": str(runtime_prefix()), "ROS_ETC_DIR": str(runtime_prefix() / "etc/ros"),
    }


def solver_command(task, work, public_desc, evidence, argv):
    cmd = base_command(runtime_prefix(), private_network=False)
    cmd.remove("--unshare-ipc")
    i = cmd.index("/dev/shm")
    cmd[i - 1:i + 1] = ["--bind", "/dev/shm", "/dev/shm"]
    cmd += ["--bind", str(work), "/work", "--bind", str(evidence), "/evidence",
            "--ro-bind", str(public_desc), "/task/task.json",
            "--setenv", "ROS_DOMAIN_ID", "151", "--setenv", "ROS_LOG_DIR", "/tmp/ros-logs"]
    if task in SDK:
        cmd += ["--ro-bind", str(SDK[task]), "/sdk", "--ro-bind", str(DEPS), "/sdk_deps",
                "--setenv", "PYTHONPATH", "/sdk:/sdk_deps",
                "--setenv", ("GO2" if task == "Q03" else "G1") + "_SDK_DOMAIN_ID", "152"]
    return cmd + ["--chdir", "/work", "--", "/bin/bash", "-c", ROS_SETUP,
                  "core8-solver", *argv]


def score(task, case, record, evidence):
    settings = json.loads((case / "predicate.json").read_text())
    report = evidence / "report.json"
    answer = None
    if task != "H07":
        with suppress(OSError, UnicodeError, json.JSONDecodeError):
            if report.is_file() and not report.is_symlink() and report.stat().st_size <= 16384:
                answer = json.loads(report.read_text())
    if task == "T03":
        physical = json.loads((record / "warehouse-evidence.json").read_text())
        claim = answer.get("blocked_aisle") if isinstance(answer, dict) else None
        observed = {
            "visited_all_aisles": len(physical["visits"]) == 3,
            "correct_blocked_aisle": type(claim) is int and claim == settings["blocked"],
            "returned_to_duty": physical["returned"],
        }
    elif task == "Q03":
        expected = settings["expected_inventory"]
        observed = {
            "correct_devices": sum(isinstance(answer, dict) and answer.get(key) == value
                                   for key, value in expected.items()),
            "exact_inventory": answer == expected,
        }
    else:
        physical = json.loads((record / "evaluation.json").read_text())
        observed = {"released_stable_in_tray": physical["task_effect_pass"]}
    success = observed["exact_inventory"] if task == "Q03" else all(observed.values())
    return {"success": bool(success), "task_evidence": observed}


def wait_ready(proc, log_path, token):
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError("Simulator exited before public controls became available")
        if token in log_path.read_text(errors="replace"):
            return
        time.sleep(.1)
    raise TimeoutError("Public interface readiness timeout")


def verify_reset(case, record):
    for name in ("initial-state.json", "initial-frame.png"):
        if sha(case / "reset" / name) != sha(record / name):
            raise RuntimeError(f"Native reset differs from frozen {name}")


def stop_sim(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGTERM)
    try:
        return proc.wait(timeout=20)
    except subprocess.TimeoutExpired:
        proc.kill()
        return proc.wait()


def run_inner(task, case, record, public, argv):
    evidence = public / "evidence"
    (evidence / ".runtime-ready").unlink(missing_ok=True)
    log_path = record / "sim.log"
    desc = public / "task.json"
    manifest = json.loads((case / "case.json").read_text())
    stage = {"started": False, "valid": False}
    with log_path.open("x") as log:
        sim = subprocess.Popen([sys.executable, "-B", str(ROOT / "driver.py"), str(case), str(record)],
                               stdout=log, stderr=subprocess.STDOUT, env=source_env(task, record))
        try:
            wait_ready(sim, log_path, READY[task])
            if manifest["formal"]:
                verify_reset(case, record)
            command = solver_command(task, public / "work", desc, evidence, argv)
            with (record / "program-output.log").open("x") as log_solver:
                with subprocess.Popen(command, stdout=log_solver, stderr=subprocess.STDOUT) as solver:
                    ready = evidence / ".runtime-ready"
                    deadline = time.monotonic() + 8
                    while not ready.exists() and solver.poll() is None and time.monotonic() < deadline:
                        time.sleep(.02)
                    if not ready.exists():
                        solver.terminate()
                        raise RuntimeError("The isolated public process did not start")
                    (record / ".start").touch(exist_ok=False)
                    stage["started"] = True
                    started = time.monotonic()
                    while solver.poll() is None and sim.poll() is None:
                        if time.monotonic() - started >= manifest["budget"]["run_wall_seconds"]:
                            stage["termination"] = "wall_budget"
                            break
                        time.sleep(.1)
                    if solver.poll() is None:
                        solver.terminate()
                        try:
                            solver.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            solver.kill()
                            solver.wait()
                    stage["program_exit"] = solver.returncode
                    stage["controller_wall_seconds"] = time.monotonic() - started
                    stage.setdefault("termination", "sim_budget" if sim.poll() is not None else "controller_exit")
        except (OSError, RuntimeError, TimeoutError) as exc:
            stage["blocker"] = str(exc)
        finally:
            stage["sim_exit"] = stop_sim(sim)

    if stage["started"] and stage["sim_exit"] == 0 and "blocker" not in stage:
        try:
            stage.update(score(task, case, record, evidence), valid=True)
        except (OSError, ValueError, KeyError) as exc:
            stage["blocker"] = f"Private evaluation unavailable: {exc}"
    elif "blocker" not in stage:
        stage["blocker"] = "Simulator or runtime failure"
    write_json(record / "trial.json", {
        "task": task, "case": manifest["case"], "formal": manifest["formal"], **stage,
    })
    return 0 if stage["valid"] else 1


def setup_public(task, public):
    public.mkdir(parents=True, exist_ok=False)
    (public / "work").mkdir()
    (public / "evidence").mkdir()
    write_json(public / "task.json", {
        "model": TASKS[task][0], "goal": TASKS[task][1],
        "public_control": " ".join(filter(None, (ENTRY[task], REPORT[task]))),
    })


def verify_frozen(task, case):
    manifest = ROOT / "frozen" / task / "freeze.json"
    frozen = json.loads(manifest.read_text())
    index = frozen["cases"][case.name]
    for path, digest in index["files"].items():
        if sha(case / path) != digest:
            raise ValueError(f"Frozen case changed: {path}")
    for path, digest in index["read_only_dependencies"].items():
        if sha(path) != digest:
            raise ValueError(f"Frozen dependency changed: {path}")
    for path, digest in frozen["runner_files"].items():
        if sha(path) != digest:
            raise ValueError(f"Frozen runner changed: {path}")


def launch(task, case_id, method, trial_id, argv):
    if not argv:
        raise ValueError("Provide a program after --")
    if case_id == "practice":
        case = ROOT / "dev/scenes" / task
        record = ROOT / "dev/runs" / task / trial_id
    else:
        case = ROOT / "frozen" / task / case_id
        verify_frozen(task, case)
        record = ROOT / "formal-runs" / task / method / case_id / trial_id
    public = ROOT / "public" / task / trial_id
    if not public.is_dir() or public.is_symlink():
        raise ValueError("Initialize the clean public workspace before running")
    record.mkdir(parents=True, exist_ok=False)
    reference_meta = json.loads((case / "case.json").read_text())
    write_json(record / "launch.json", {"method": method, "trial_id": trial_id,
                                        "case": case_id, "budget": reference_meta["budget"]})
    cmd = base_command(runtime_prefix(), private_network=True)
    cmd += ["--ro-bind", str(ROOT), str(ROOT), "--bind", str(record), str(record),
            "--bind", str(public), str(public)]
    paths = (PROJECT / "robots", PROJECT / "infrastructure", SCOUT / "robots",
             SCOUT / "infrastructure")
    for path in paths:
        cmd += ["--ro-bind", str(path), str(path)]
    cmd += ["--chdir", str(record), "--", str(Path(sys.executable).resolve()), "-B", str(Path(__file__).resolve()),
            "_run", task, str(case), str(record), str(public), *argv]
    return subprocess.call(cmd)


def main():
    if sys.argv[1:2] == ["_run"]:
        _, _, task, case, record, public, *argv = sys.argv
        return run_inner(task, Path(case), Path(record), Path(public), argv)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare", "run"])
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("trial_id", type=slug)
    parser.add_argument("case", choices=["practice", "01", "02", "03", "04", "05"], nargs="?", default="practice")
    parser.add_argument("--method", type=slug, default="infrastructure")
    argument_end = sys.argv.index("--") if "--" in sys.argv else len(sys.argv)
    args = parser.parse_args(sys.argv[1:argument_end])
    argv = sys.argv[argument_end + 1:]
    if args.action == "prepare":
        setup_public(args.task, ROOT / "public" / args.task / args.trial_id)
        return 0
    return launch(args.task, args.case, args.method, args.trial_id, argv)


if __name__ == "__main__":
    raise SystemExit(main())
