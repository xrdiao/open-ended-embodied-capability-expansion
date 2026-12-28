"""Common solver Python and independent guards for the original Z13 resets."""
import hashlib
from pathlib import Path

START = {
    "supine": (
        "367d33134cd2d4caf97bac303ab322eab97d4e66323626d1f1384114a19a5a15",
        "20acedde92f4b51cd268cc6460638e2b5b3e8ba5643d439f93cde33095138a85",
    ),
    "h1": (
        "3f30b12547cd602ef2bbed522341a9c58e9c4cc0551876ec46e4a6f63ccae7ca",
        "2d8e37df21db0cf13d3e848ff373342fe4c27fd65af9d65ba60aacfe80195543",
    ),
}
REPO = Path(__file__).resolve().parents[2]
JUDGE_PY = Path.home() / "miniforge3/envs/franka_ros/bin/python"

def add_runtime(args, root):
    return args + [
        "--ro-bind", str(root / "python"), "/opt/oce-python",
        "--setenv", "OCE_PYTHON", "/opt/oce-python/bin/python3",
    ]

def check_snapshot(folder, case, *, frame=False):
    import numpy as np
    reset_sha, frame_sha = START[case]
    with np.load(folder / "reset.npz") as reset:
        actual = hashlib.sha256(b"".join(reset[k].tobytes()
            for k in ("qpos", "qvel", "ctrl", "acc"))).hexdigest()
    if actual != reset_sha:
        raise RuntimeError(f"Z13 reset mismatch {case}: {actual}")
    if frame:
        with np.load(folder / "trace.npz") as trace:
            actual = hashlib.sha256(b"".join(trace[k][0].tobytes()
                for k in ("measures", "qpos50", "ctrl50"))).hexdigest()
        if actual != frame_sha:
            raise RuntimeError(f"Z13 first frame mismatch {case}: {actual}")

def verify_reset(folder, case, *, frame=False):
    import subprocess
    subprocess.run(
        [str(JUDGE_PY), "-B", __file__, str(folder), case, "frame" if frame else "reset"],
        check=True, timeout=10,
    )

if __name__ == "__main__":
    import sys
    check_snapshot(Path(sys.argv[1]), sys.argv[2], frame=sys.argv[3] == "frame")

def proxy_environment():
    args = []
    if "OCE_PROXY_SOCKET" in __import__("os").environ:
        for key in ("http_proxy", "https_proxy", "all_proxy", "HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY"):
            args += ["--setenv", key, "http://127.0.0.1:18756"]
        for key in ("NO_PROXY", "no_proxy"):
            args += ["--setenv", key, "localhost,127.0.0.1,::1"]
    return args

def private_host(root, runner, log_dir, online):
    import os
    import subprocess
    import sys
    import time
    proxy_socket = root / "device" / ("p." + str(os.getpid()))
    public_http = runner / "public_http.py"
    proxy = None
    env = dict(os.environ, OCE_NET_PRIVATE="1")
    env.pop("OCE_PROXY_SOCKET", None)
    sandbox = ["bwrap", "--unshare-user", "--unshare-net", "--ro-bind", "/", "/",
               "--bind", str(root), str(root), "--proc", "/proc", "--dev", "/dev",
               "--tmpfs", "/dev/shm", "--tmpfs", "/tmp"]
    # The trusted host-side simulator process needs the local GPU for EGL;
    # the inner solver sandbox created by base_command still has no GPU binds.
    for device in sorted(Path('/dev').glob('nvidia*')):
        if device.is_char_device():
            sandbox += ["--dev-bind", str(device), str(device)]
    if Path('/dev/dri').exists():
        sandbox += ["--dev-bind", "/dev/dri", "/dev/dri"]
    sandbox += ["--"]
    entry = [sys.executable, "-B", str(runner / "host.py"), *sys.argv[1:]]
    try:
        if online:
            env["OCE_PROXY_SOCKET"] = str(proxy_socket)
            with (log_dir / "proxy.log").open("w") as log:
                proxy = subprocess.Popen(
                    [sys.executable, "-B", str(public_http), "public", str(proxy_socket)],
                    stdout=log, stderr=subprocess.STDOUT,
                )
            until = time.monotonic() + 5
            while not proxy_socket.is_socket():
                if proxy.poll() is not None or time.monotonic() >= until:
                    raise RuntimeError("Public Internet proxy unavailable")
                time.sleep(.05)
            wrapper = """set -e
                "$1" -B "$2" bridge "$3" &
                bridge=$!
                trap 'kill "$bridge" 2>/dev/null || true' EXIT
                "$1" -B -c 'import socket,time
for attempt in range(50):
 try:
  with socket.create_connection(("127.0.0.1",18756),.1): break
 except OSError: time.sleep(.05)
else: raise SystemExit("Public proxy bridge unavailable")'
                shift 3
                "$@"
            """
            entry = ["/bin/bash", "-c", wrapper, "proxy", sys.executable,
                     str(public_http), str(proxy_socket), *entry]
        return subprocess.run(sandbox + entry, env=env).returncode
    finally:
        if proxy is not None:
            proxy.terminate()
            proxy.wait(timeout=5)
            proxy_socket.unlink(missing_ok=True)
