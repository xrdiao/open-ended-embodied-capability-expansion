"""Exercise the public protocol on independent practice instances only."""
import base64
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from public_session import exchange


def mock_proxy(path):
    parent = Path.cwd()
    with socket.socket(socket.AF_UNIX) as server:
        os.chdir(path.parent)
        try:
            server.bind(path.name)
        finally:
            os.chdir(parent)
        server.listen(1)
        conn, _ = server.accept()
        with conn:
            request = conn.recv(16384)
            assert b"http://public-probe.example/fixture" in request
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Length: 15\r\nConnection: close\r\n\r\npublic-probe-ok")


@contextmanager
def session(task, group, label, proxy=False):
    name = f"relay-{group.lower()}-{task.lower()}-{label}"
    public = ROOT / "public" / task / name
    subprocess.run([sys.executable, "-B", "trial.py", "prepare", task, name], cwd=ROOT, check=True)
    if proxy:
        handler = threading.Thread(target=mock_proxy, args=(public / "evidence/proxy.sock",), daemon=True)
        handler.start()
        limit = time.monotonic() + 2
        while not (public / "evidence/proxy.sock").is_socket() and time.monotonic() < limit:
            time.sleep(.02)
    with (ROOT / "dev" / f"{name}.log").open("x") as log:
        run = subprocess.Popen([sys.executable, "-B", "public_session.py", "open", task,
                                name, "practice", "--method", group],
                               cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
        path = public / "evidence/control.sock"
        limit = time.monotonic() + 35
        while not path.is_socket() and run.poll() is None and time.monotonic() < limit:
            time.sleep(.05)
        try:
            assert path.is_socket(), (task, group, "missing public socket")
            yield path, name
        finally:
            if path.is_socket():
                ask(path, "finish")
            if run.poll() is None:
                run.wait(timeout=23)


def ask(path, op, ok=True, **fields):
    response = exchange(path, {"id": op, "op": op, **fields})
    assert response["id"] == op and response["ok"] == ok, response
    return response.get("result")


def checks(test):
    if test == "shell":
        for group in ("O1", "O2"):
            with session("T03", group, "04", proxy=True) as (path, name):
                about = ask(path, "describe")
                assert about["shell"] is True and about["proxy"] == (group == "O1")
                ask(path, "shell.run", command="export PROBE_RETAINED=21; mkdir -p /work/sub; cd /work/sub")
                out = ask(path, "shell.run", command='printf "%s %s" "$PROBE_RETAINED" "$PWD"')
                assert out["output"].strip() == "21 /work/sub"
                assert ask(path, "shell.run", command="test ! -e /home/sysu/atest")["exit_code"] == 0
                if group == "O1":
                    out = ask(path, "shell.run", command="curl -fsS http://public-probe.example/fixture")
                    assert out["exit_code"] == 0 and out["output"].endswith("public-probe-ok"), out
                else:
                    assert ask(path, "shell.run", command="test -z \"$http_proxy\"")["exit_code"] == 0
                receipt = ask(path, "report.submit", report={"interface_probe": True})
                assert receipt == {"submitted": True}
                print(group, "persistent Bash, task-scope mounts and proxy selection verified", name, flush=True)
        return
    task = test
    with session(task, "C1", "04") as (path, name):
        assert ask(path, "describe")["shell"] is False
        ask(path, "shell.run", ok=False, command="pwd")
        if task == "T03":
            assert len(ask(path, "ros.read", endpoint="/scan")["ranges"]) == 360
            assert ask(path, "ros.call", endpoint="/control/enable")["success"]
            sent = ask(path, "ros.publish", endpoint="/cmd_vel", stamp=True,
                       message={"header": {"frame_id": "base_link"}, "twist": {"linear": {"x": .05}}})
            assert sent["published"] == 1
            assert json.loads(ask(path, "ros.call", endpoint="/control/status")["message"])["accepted"] >= 1
        elif task == "Q03":
            rgb = ask(path, "sdk.call", group="video", method="GetImageSample")
            assert rgb["code"] == 0 and base64.b64decode(rgb["jpeg"]["data"])[:2] == b"\xff\xd8"
            assert ask(path, "sdk.call", group="sport", method="StopMove") == 0
            assert "tick" in ask(path, "dds.read", endpoint="rt/lowstate")
        else:
            rgb = ask(path, "ros.read", endpoint="/camera/color/image_raw")
            assert [rgb["width"], rgb["height"], rgb["encoding"]] == [320, 240, "rgb8"]
            assert ask(path, "sdk.call", group="loco", method="GetFsmId")[0] == 0
            assert "tick" in ask(path, "dds.read", endpoint="rt/lowstate")
        print(task, "fixed native C1 operations and shell exclusion verified", name, flush=True)


if __name__ == "__main__":
    checks(sys.argv[1])
