"""Local device adapter using the frozen robot protocol and bwrap."""
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
from threading import Lock, Thread
import time
import traceback

from common import BUDGET, CWM, ROOT, RUNNER, SCENES, PRACTICE, append, read, save

PYTHON_PATH = "/opt/oce-python"
SOLVER_PACKAGES = ("numpy", "scipy", "PIL", "pillow", "pip", "requests", "urllib3",
                   "idna", "charset_normalizer", "certifi", "packaging")
SOLVER_LIBRARIES = ("libz", "libzstd", "libbz2", "liblzma", "libffi", "libsqlite3",
                    "libssl", "libcrypto", "libstdc++", "libgcc_s", "libexpat",
                    "libreadline", "libtinfo", "libtinfow", "libncursesw", "libuuid")
ACCOUNT_PROBE = "https://pypi.org/simple/six/"


def base():
    cmd = ["/usr/bin/bwrap", "--unshare-user", "--unshare-pid", "--unshare-ipc",
           "--die-with-parent", "--cap-drop", "ALL", "--clearenv", "--proc", "/proc",
           "--dev", "/dev", "--tmpfs", "/tmp", "--dir", "/run"]
    for path in ("/usr", "/bin", "/lib", "/lib64", "/etc/ssl/certs",
                 "/etc/alternatives", "/etc/ld.so.cache"):
        if Path(path).exists():
            cmd.extend(("--ro-bind", path, path))
    return cmd


def solver_python(cmd):
    cmd.extend(("--ro-bind", str(CWM / "bin/python3.12"), f"{PYTHON_PATH}/bin/python3.12"))
    for name in ("python", "python3"):
        cmd.extend(("--symlink", "python3.12", f"{PYTHON_PATH}/bin/{name}"))
    lib = CWM / "lib"
    for file in lib.iterdir():
        if file.is_file() and file.name.split(".so", 1)[0] in SOLVER_LIBRARIES and ".so" in file.name:
            cmd.extend(("--ro-bind", str(file.resolve()), f"{PYTHON_PATH}/lib/{file.name}"))

    std = lib / "python3.12"
    for file in std.iterdir():
        if file.name not in {"site-packages", "__pycache__"}:
            cmd.extend(("--ro-bind", str(file.resolve()), f"{PYTHON_PATH}/lib/python3.12/{file.name}"))
    for file in (std / "site-packages").iterdir():
        if file.name.split(".", 1)[0].split("-", 1)[0] in SOLVER_PACKAGES:
            cmd.extend(("--ro-bind", str(file.resolve()),
                        f"{PYTHON_PATH}/lib/python3.12/site-packages/{file.name}"))
    for key, value in {
        "PATH": f"{PYTHON_PATH}/bin:/usr/bin:/bin",
        "OCE_PYTHON": f"{PYTHON_PATH}/bin/python3",
        "HOME": "/work",
        "PIP_DISABLE_PIP_VERSION_CHECK": "1",
        "PYTHONDONTWRITEBYTECODE": "1",
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "MKL_NUM_THREADS": "1",
    }.items():
        cmd.extend(("--setenv", key, value))


def stop(process, sig=signal.SIGTERM, timeout=5):
    if process is None:
        return
    if process.poll() is None:
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    return process.wait()


def wait_socket(process, relative, cwd, seconds):
    until = time.monotonic() + seconds
    while not (cwd / relative).is_socket():
        if process.poll() is not None or time.monotonic() >= until:
            raise RuntimeError(f"{relative} did not become available")
        time.sleep(.05)


def sandbox(work, log, command, limit, *, state=None, formal=False, deadline=None,
            offline_probe=False):
    """One private replay, with a fresh renderer when a robot is requested."""
    assert not offline_probe or log.is_relative_to(ROOT / "preflight")
    cmd = base()
    if not offline_probe and formal:
        cmd += ["--unshare-net"]
    solver_python(cmd)
    cmd.extend(("--bind", str(work), "/work", "--chdir", "/work"))
    renderer = None
    proxy = None
    begin = time.monotonic()
    try:
        if state is not None:
            public = log / "public"
            public.mkdir()
            shutil.copyfile(RUNNER / "robot_cli.py", public / "robot")
            (public / "robot").chmod(0o755)
            shutil.copyfile(RUNNER / "INTERFACE_storage.md", public / "INTERFACE.md")
            run_robot = [
                str(ROOT.parent / "apple/.runtime/bin/python"), "-B", "-u", str(RUNNER / "robot_server.py"),
                "--socket", "robot.sock", "--trace-dir", str(log / "robot"),
                "--model", str(SCENES / f"model_{state}.xml"), "--state", state,
                "--evaluation", str(SCENES / "evaluation.json"),
            ]
            if not formal:
                run_robot += ["--practice"]
            env = {
                "PATH": "/usr/bin:/bin", "HOME": str(log), "LANG": "C.UTF-8",
                "MUJOCO_GL": "osmesa", "PYOPENGL_PLATFORM": "osmesa",
                "LIBGL_ALWAYS_SOFTWARE": "1", "GALLIUM_DRIVER": "llvmpipe",
                "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1",
                "MKL_NUM_THREADS": "1", "LP_NUM_THREADS": "2",
                "CUDA_VISIBLE_DEVICES": "", "PYTHONNOUSERSITE": "1",
                "GALLIUM_SHADER_CACHE_DISABLE": "true", "MESA_SHADER_CACHE_DISABLE": "true",
            }
            with (log / "server.log").open("w") as stream:
                renderer = subprocess.Popen(run_robot, cwd=public, env=env, stdin=subprocess.DEVNULL,
                    stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            wait_socket(renderer, "robot.sock", public, 30)
            cmd.extend(("--ro-bind", str(public), "/run/public",
                        "--setenv", "ROBOT_INTERFACE", "/run/public/robot",
                        "--setenv", "ROBOT_SOCKET", "/run/public/robot.sock"))
        if not formal and not offline_probe:
            with (log / "proxy.log").open("w") as stream:
                proxy = subprocess.Popen([sys.executable, "-B", str(RUNNER / "public_http.py"),
                    "public", "proxy.sock"], cwd=log, stdin=subprocess.DEVNULL,
                    stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            wait_socket(proxy, "proxy.sock", log, 5)
            for name in ("http_proxy", "https_proxy", "all_proxy",
                         "HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY"):
                cmd.extend(("--setenv", name, "http://127.0.0.1:18756"))
        boundary = Path("/proc/self/ns/net").readlink().as_posix()
        setup = ""
        if not offline_probe:
            setup = """if [ "$(readlink /proc/self/ns/net)" = "$1" ] ||
                [ "$(/usr/bin/python3 -B -c 'import socket; print(" ".join(n for _, n in socket.if_nameindex()))')" != lo ]; then
                    echo "Device network isolation unavailable" >&2
                    exit 125
                fi
                shift
                """
        cmd.extend(("--", "/bin/bash", "-c",
                    setup + 'echo "OCE_DEVICE_READY"; exec /bin/bash -c "$1"', "sandbox",
                    *([] if offline_probe else [boundary]), command))
        if proxy is not None:
            # The bridge and inner sandbox share the network namespace only.
            # The inner sandbox cannot see the bridge's PID, host tree or socket.
            guard = [
                "/usr/bin/bwrap", "--unshare-user", "--unshare-net",
                "--ro-bind", "/", "/", "--dev", "/dev", "--proc", "/proc",
                "--bind", str(work), str(work), "--chdir", str(log), "--",
                "/bin/bash", "-c",
                """set -e
                "$1" -B "$2" bridge proxy.sock &
                bridge=$!
                trap 'kill "$bridge" 2>/dev/null || true' EXIT
                "$1" -B -c 'import socket,time
for attempt in range(50):
    try:
        with socket.create_connection(("127.0.0.1",18756),.1): break
    except OSError: time.sleep(.05)
else: raise SystemExit(125)'
                shift 2
                "$@"
                """, "proxy", sys.executable, str(RUNNER / "public_http.py"),
            ]
            cmd = guard + cmd
        if deadline is not None:
            limit = min(limit, deadline - time.time())
        if limit <= 0:
            return {"rc": 124, "output": "", "error": "budget elapsed"}
        with (log / "out").open("wb") as output:
            process = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=output,
                stderr=subprocess.STDOUT, start_new_session=True)
            try:
                rc = process.wait(timeout=limit)
            except subprocess.TimeoutExpired:
                stop(process, signal.SIGKILL)
                rc = 124
        with (log / "out").open("rb") as output:
            ready = False
            while line := output.readline(10001):
                if line == b"OCE_DEVICE_READY\n":
                    ready = True
                    break
                if output.tell() > 10000:
                    break
            public_start = output.tell() if ready else 0
            output.seek(max(public_start, output.seek(0, os.SEEK_END) - 16000))
            tail = output.read().decode(errors="replace")
        renderer_rc = stop(renderer, signal.SIGINT, timeout=20)
        renderer = None
        answer = {"rc": rc, "output": tail, "wall_seconds": time.monotonic() - begin}
        if not ready:
            answer.update(error="isolated device runtime failed", facility=True)
        if state is not None:
            robot = read(log / "robot/result.json")
            if renderer_rc != 0 or robot is None:
                answer.update(error="simulator did not finalize", facility=True)
            elif formal:
                answer["robot_result"] = robot
        return answer
    except Exception:
        (log / "exception.log").write_text(traceback.format_exc())
        return {"rc": 125, "output": "", "error": "local device infrastructure failure", "facility": True}
    finally:
        stop(renderer, signal.SIGINT)
        stop(proxy)


class Device:
    """Serialize and journal each seat's at-most-once device requests."""

    def __init__(self, seat, work, logs, frozen, *, offline_probe=False):
        self.seat = seat
        self.work = work
        self.logs = logs
        self.frozen = frozen
        self.offline_probe = offline_probe
        self.gate = Lock()
        self.active = None
        self.deadline = (read(logs / "budget.json") or {}).get("deadline")
        self.log = logs / "device.jsonl"

    def call(self, args):
        operation, request = args.get("operation"), args.get("request")
        if operation not in {"shell", "robot", "submit", "result"} or not (
            isinstance(request, str) and re.fullmatch(r"[a-zA-Z0-9_-]{1,48}", request)
        ):
            return {"error": "invalid operation or request"}
        command = args.get("command", "")
        if not isinstance(command, str) or len(command.encode()) > 96000:
            return {"error": "invalid command"}
        path = self.logs / request
        with self.gate:
            if not path.is_dir() and operation != "result":
                if self.frozen.exists():
                    return {"error": "closed: submitted"}
                if self.deadline is not None and time.time() >= self.deadline:
                    return {"error": "closed: time budget expired"}
                if self.active is not None and self.active.is_alive():
                    return {"error": f"wait for id {self.active.name} with result"}
                if operation in {"robot", "shell"} and not command.strip():
                    return {"error": "command required"}
                if self.deadline is None:
                    start = time.time()
                    self.deadline = start + BUDGET
                    save(self.logs / "budget.json", {"first_device_at": start, "deadline": self.deadline})
                path.mkdir()
                save(path / "request.json", args)
                self.active = Thread(name=request, target=self.execute, args=(operation, command, path))
                self.active.start()
            elif not path.is_dir():
                return {"error": "unknown request"}
        until = time.monotonic() + 9
        while not (path / "response.json").exists() and time.monotonic() < until:
            time.sleep(.05)
        return read(path / "response.json") or {"pending": request}

    def execute(self, operation, command, path):
        append(self.log, action="begin", operation=operation, request=path.name)
        try:
            if operation == "submit":
                answer = self.freeze("manual", path.name)
            else:
                answer = sandbox(self.work, path, command, 180 if operation == "robot" else 150,
                                 state=PRACTICE if operation == "robot" else None,
                                 deadline=self.deadline, offline_probe=self.offline_probe)
        except Exception:
            (path / "exception.log").write_text(traceback.format_exc())
            answer = {"error": "local device infrastructure failure", "facility": True}
        if answer.get("facility"):
            answer.pop("output", None)
        answer.update(slot=self.seat, request=path.name,
                      remaining_s=max(0, int(self.deadline - time.time())))
        append(self.log, action="end", operation=operation, request=path.name,
               rc=answer.get("rc"), facility=answer.get("facility", False), submitted=answer.get("submitted"))
        save(path / "response.json", answer)

    def settle(self):
        if self.active is not None:
            self.active.join()

    def freeze(self, route, request=None):
        if self.frozen.exists():
            return {"error": "already frozen"}
        entry = self.work / "run.sh"
        if not entry.is_file() or entry.is_symlink():
            return {"error": "regular run.sh missing"}
        record = {"submitted": True, "route": route, "slot": self.seat,
                  "frozen_at": time.time(), "deadline": self.deadline,
                  "source_note": (self.work / "SOURCES.md").is_file(), "request": request}
        save(self.logs / "freeze-intent.json", record)
        self.work.rename(self.frozen)
        save(self.logs / "freeze.json", record)
        return record

