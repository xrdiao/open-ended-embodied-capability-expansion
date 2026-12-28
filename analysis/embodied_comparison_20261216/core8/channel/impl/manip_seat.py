#!/usr/bin/env python3
"""Expose the public manipulator socket to the native study relay."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import queue
import shutil
import signal
import socket
import subprocess
import threading
import time
from types import SimpleNamespace

from network import ExternalWeb, WebHandler
from panda_seat_v2 import CORE, IMPL, Seat, atomic

MANIP = CORE / "manip"
ALLOWED = {"describe", "practice_reset", "start", "state", "frame", "document", "step", "finish"}


class ManipSeat(Seat):
    def __init__(self, arm, case):
        self.arm = arm
        self.deadline = time.monotonic() + 3300
        self.stage = "practice"
        self.private = Path("private")
        for path in ("public", "net", "work", "inbox", "outbox", "private"):
            Path(path).mkdir()
        for source in (IMPL / "network.py", IMPL / "sandbox_boot.py", MANIP / "public" / "control.py"):
            shutil.copyfile(source, Path("public") / source.name)
        self.trace = (self.private / "broker.jsonl").open("x", buffering=1)
        self.robot = SimpleNamespace(requests=queue.Queue())
        self.jobs = ThreadPoolExecutor(max_workers=1)
        self.scene = None
        self.plant_log = (self.private / "plant.log").open("x")
        self.plant = subprocess.Popen(
            ["bash", str(MANIP / "private" / "run.sh"), "seat", "--case", case, "--out", "private/plant",
             "--socket", "public/robot.sock"], stdin=subprocess.DEVNULL, stdout=self.plant_log,
            stderr=subprocess.STDOUT,
        )
        until = time.monotonic() + 30
        while not Path("public/robot.sock").is_socket():
            if self.plant.poll() is not None or time.monotonic() > until:
                raise RuntimeError("public socket did not become ready")
            time.sleep(.1)
        if arm in {"O1", "C1"}:
            self.web = ExternalWeb("net/web.sock", WebHandler)
            threading.Thread(target=self.web.serve_forever, daemon=True).start()

    def control(self, args):
        operation = args.get("operation")
        if operation not in ALLOWED:
            raise ValueError("unknown robot operation")
        arguments = {key: value for key, value in args.items() if key != "operation"}
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
            client.settimeout(90)
            client.connect("public/robot.sock")
            client.sendall((json.dumps({"op": operation, **arguments}) + "\n").encode())
            with client.makefile("rb") as stream:
                reply = json.loads(stream.readline())
        if not reply["ok"]:
            raise ValueError(reply["error"])
        result = reply["data"]
        if operation == "start":
            self.stage = "formal"
            self.deadline = time.monotonic() + 1800
        if operation == "frame" and not args.get("depth"):
            result["images"] = {args["camera"]: result.pop("data")}
        self.log("control_request", operation=operation)
        return result

    def request(self, name, args):
        if self.stage == "practice" and (self.private / "plant" / "formal").exists():
            self.stage = "formal"
            self.deadline = time.monotonic() + 1800
        return super().request(name, args)

    def finish(self, reason):
        if self.stage == "closed":
            return
        if self.plant.poll() is None:
            self.plant.send_signal(signal.SIGINT)
            try:
                self.plant.wait(timeout=12)
            except subprocess.TimeoutExpired:
                self.plant.terminate()
        self.plant_log.close()
        self.log("broker_closed", reason=reason)
        atomic(self.private / "broker-status.json", {"reason": reason, "plant_exit": self.plant.poll()})
        self.stage = "closed"
        self.deadline = time.monotonic() + 300


def main():
    args = argparse.ArgumentParser()
    args.add_argument("directory", type=Path)
    args.add_argument("--arm", choices=("O1", "O2", "C1"), required=True)
    args.add_argument("--case", required=True)
    request = args.parse_args()
    request.directory.mkdir(mode=0o700)
    os.chdir(request.directory)
    run = ManipSeat(request.arm, request.case)
    try:
        run.serve()
    finally:
        if run.stage != "closed":
            run.finish("broker_failure")


if __name__ == "__main__":
    main()
