"""Optional local program/driver lifecycle coupling; never judges task effects."""
from __future__ import annotations

import os
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

from ros_domain import atomic_json, runtime_env


def utc():
    return datetime.now(timezone.utc).isoformat()


def terminate_group(child, grace=3.0):
    """Signal only the session created for this program, not other controllers."""
    if child is None:
        return
    try:
        os.killpg(child.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        child.poll()
        try:
            os.killpg(child.pid, 0)
        except ProcessLookupError:
            break
        time.sleep(.05)
    else:
        try:
            os.killpg(child.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    child.wait(timeout=5)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        try:
            os.killpg(child.pid, 0)
        except ProcessLookupError:
            return
        time.sleep(.05)
    raise RuntimeError("Program process group stop unconfirmed")


def execute(ws, meta, runs, *, practice, model, seconds, argv, launch, manager, receipt_name, isolate=False, gpu=False):
    """Use exactly one newly started run, preserving its existing budget/driver.
    
    The program is caller-supplied and runs on the robot host with the normal
    authorized workspace and environment. With isolate=True the program sees
    only public mounts. A zero exit code is not a task success verdict.
    """
    if not argv or not argv[0]:
        raise ValueError("Provide the local program after --")
    if manager.RUNS.exists() and any(
        manager.status(p.parent)["driver_alive"]
        for p in manager.RUNS.glob("*/*/launch.json")
    ):
        raise RuntimeError("A project simulation is already active")
    # Resolve the executable before consuming a run; argv never passes through a shell.
    import shutil
    executable = shutil.which(argv[0], path=os.environ.get("PATH"))
    if executable is None:
        raise ValueError("Program executable not found: " + argv[0])
    argv = [executable, *argv[1:]]
    interrupt = None
    def request_stop(signum, _frame):
        nonlocal interrupt
        interrupt = signum
    previous = {s: signal.signal(s, request_stop) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    child = None
    run_dir = None
    evidence = None
    result = None
    try:
        if interrupt is not None:
            raise InterruptedError("Interrupted before launch")
        def capture(owned):
            nonlocal run_dir, evidence, result
            run_dir = owned
            evidence = ws / "evidence" / owned.name
            result = dict(run=owned.name, kind="practice" if practice else "formal",
                          program=argv, started_at_utc=utc(), state="starting",
                          program_exit_code=None, driver_stopped=False,
                          execution_isolation="public_mounts" if isolate else "host", gpu_requested=bool(gpu),
                          stop_receipt_present=False, task_effect="not_evaluated_by_runner",
                          log=str((evidence/"program.log").relative_to(ws)))
            evidence.mkdir(exist_ok=True)
            atomic_json(evidence/"program_result.json", result)
        info = launch(ws, meta, runs, practice, model, seconds, on_started=capture)
        record = evidence / "program_result.json"
        print(f"PROGRAM_RUN {info['run']} {result['log']}", flush=True)
        env = os.environ.copy()
        env.update(runtime_env(info["ros_domain_id"]))
        if isolate and env.get("OCE_PRIVATE_PRACTICE_NAMESPACE") != "1":
            env["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        if "sdk_domain_id" in info:
            env.update(G1_SDK_DOMAIN_ID=str(info["sdk_domain_id"]), GO2_SDK_DOMAIN_ID=str(info["sdk_domain_id"]))
        if "domain" in info:
            env.update(G1_SDK_DOMAIN_ID=str(info["domain"]), GO2_SDK_DOMAIN_ID=str(info["domain"]))
        env["ROBOT_TASK_RUN"] = info["run"]
        env["ROBOT_PROGRAM_EVIDENCE"] = str(evidence)
        env["PYTHONUNBUFFERED"] = "1"
        if interrupt is not None:
            result.update(state="interrupted", reason="signal before program start")
        elif not manager.status(run_dir)["driver_alive"]:
            result.update(state="driver_ended", reason="driver exited before program start")
        else:
            with (evidence/"program.log").open("xb") as log:
                command = argv
                if isolate:
                    from public_execution import controller_command
                    command = controller_command(ws, argv, env, gpu=gpu)
                child = subprocess.Popen(command, cwd=ws, env=env, stdin=subprocess.DEVNULL,
                                         stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                result.update(state="running", program_pid=child.pid)
                atomic_json(record, result)
                while True:
                    code = child.poll()
                    if code is not None:
                        result.update(state="program_exited", program_exit_code=code)
                        break
                    if interrupt is not None:
                        result.update(state="interrupted", reason=f"signal {interrupt}")
                        break
                    if not manager.status(run_dir)["driver_alive"]:
                        result.update(state="driver_ended", reason="driver ended before program")
                        break
                    time.sleep(.2)
    except Exception as error:
        if result is None:
            raise RuntimeError("Program launch not acquired; check authorized task status") from None
        result.update(state="runner_error", error_type=type(error).__name__)
    finally:
        cleanup_errors = []
        if child is not None:
            try:
                terminate_group(child)
                if result["program_exit_code"] is None:
                    result["program_exit_code"] = child.returncode
            except Exception as error:
                cleanup_errors.append("program: " + type(error).__name__)
        if run_dir is not None:
            try:
                if manager.status(run_dir)["driver_alive"]:
                    try:
                        manager.stop(run_dir)
                    except RuntimeError:
                        if manager.status(run_dir)["driver_alive"]:
                            raise
                deadline = time.monotonic() + 20
                while manager.status(run_dir)["driver_alive"] and time.monotonic() < deadline:
                    time.sleep(.1)
                result["driver_stopped"] = not manager.status(run_dir)["driver_alive"]
                result["stop_receipt_present"] = (run_dir / receipt_name).is_file()
                if not result["driver_stopped"] or not result["stop_receipt_present"]:
                    cleanup_errors.append("driver stop/receipt unconfirmed")
            except Exception as error:
                cleanup_errors.append("driver: " + type(error).__name__)
        for s, handler in previous.items():
            signal.signal(s, handler)
        if result is not None:
            result.update(finished_at_utc=utc(), cleanup_errors=cleanup_errors)
            atomic_json(evidence/"program_result.json", result)
    return result
