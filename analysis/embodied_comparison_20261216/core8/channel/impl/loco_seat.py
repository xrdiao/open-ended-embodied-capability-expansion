#!/usr/bin/env python3
"""Relay the published ROS 2/SDK2 operations through one locomotion study seat."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import io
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

from PIL import Image

from network import ExternalWeb, WebHandler
from panda_seat_v2 import CORE, IMPL, Seat, atomic

GROUP = CORE / "locomotion"
RUNTIME = CORE.parents[2] / ".runtime" / "bin" / "python"
OPERATIONS = {"describe", "ros.read", "ros.publish", "ros.call",
              "dds.read", "dds.publish", "sdk.call", "report.submit", "finish"}


class LocoSeat(Seat):
    def __init__(self, arm, case, seat, resume=False):
        self.arm = arm
        self.seat = seat
        self.task, index = case.rsplit("-", 1)
        self.case = f"{int(index) + 1:02d}"
        self.deadline = time.monotonic() + 3300
        self.stage = "practice"
        self.private = Path("private")
        if not resume:
            for child in ("net", "public", "work", "inbox", "outbox", "private"):
                Path(child).mkdir()
            for source in (IMPL / "network.py", IMPL / "sandbox_boot.py"):
                shutil.copyfile(source, Path("public") / source.name)
        self.trace = (self.private / "broker.jsonl").open("a" if resume else "x", buffering=1)
        self.scene = None
        self.jobs = ThreadPoolExecutor(max_workers=1)
        self.robot = SimpleNamespace(requests=queue.Queue())
        self.process = None
        self.active_id = None
        self.active_public = None
        self.active_web = None
        self.practice = 0
        if resume:
            self.restore_practice()
        if arm in ("O1", "C1"):
            self.web = ExternalWeb("net/web.sock", WebHandler)
            threading.Thread(target=self.web.serve_forever, daemon=True).start()

    def restore_practice(self):
        shared = GROUP / "formal-runs" / self.task / self.arm / self.case / (self.seat + "-formal")
        if (self.private / "formal-evidence.json").exists() or shared.exists():
            raise RuntimeError("A prior delivery episode cannot be relaunched.")
        failure = self.private / "broker-status.json"
        record = json.loads(failure.read_text())
        if record["reason"] != "broker_failure" or record["phase"] != "practice":
            raise RuntimeError("The scope of the original interrupted episode is unclear.")
        authority = json.loads((CORE / "receipts" / (self.seat + "-launch.json")).read_text())
        origin = authority["sysu"]
        pid = int(origin["result"]["stdout"].split("seat pid=", 1)[1].splitlines()[0])
        proc = Path("/proc") / str(pid) / "cmdline"
        if proc.exists() and self.seat.encode() in proc.read_bytes():
            raise RuntimeError("The original simulator broker is still running.")
        start = origin.get("at", origin["completedAt"]) / 1000
        remaining = start + 3300 - time.time()
        if remaining <= 0:
            raise RuntimeError("The original development window expired.")
        self.deadline = time.monotonic() + remaining
        notes = [json.loads(line) for line in (self.private / "broker.jsonl").read_text().splitlines()]
        prior = [row["episode"] for row in notes if row.get("event") == "simulator_ready"]
        if prior:
            self.active_id = prior[-1]
            self.active_public = GROUP / "public" / self.task / self.active_id
            self.practice = max(int(name.rsplit("-", 1)[-1]) for name in prior)
        for path in sorted(Path("inbox").glob("request-*.json")):
            reply = Path("outbox") / path.name.replace("request-", "response-")
            if not reply.exists():
                notice = {"error": "The previous public reply was interrupted. The same seat and work directory "
                                   "were restored. Open a new practice episode or begin delivery."}
                atomic(reply, {"success": False, "contentItems": [
                    {"type": "inputText", "text": json.dumps(notice)}]})
        failure.replace(self.private / "broker-status-before-resume.json")
        Path("net/web.sock").unlink(missing_ok=True)
        self.log("practice_recovered", prior_practice_runs=self.practice, remaining_seconds=remaining)

    def relative_socket(self, directory, filename):
        folder = os.open(directory, os.O_PATH | os.O_DIRECTORY)
        return folder, f"/proc/self/fd/{folder}/{filename}"

    def exchange(self, op, fields):
        if self.process is None or self.process.poll() is not None:
            raise ValueError("Open a practice or delivery episode before using the robot.")
        folder, path = self.relative_socket(self.active_public / "evidence", "control.sock")
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
                client.settimeout(900)
                client.connect(path)
                client.sendall((json.dumps({"id": "public", "op": op, **fields}) + "\n").encode())
                with client.makefile("rb") as stream:
                    result = json.loads(stream.readline())
        finally:
            os.close(folder)
        if not result["ok"]:
            raise ValueError(result["error"])
        return result["result"]

    def start_episode(self, case):
        previous = self.active_public
        self.stop_episode()
        ident = self.seat + ("-formal" if case != "practice" else f"-practice-{self.practice:02d}")
        public = GROUP / "public" / self.task / ident
        subprocess.run([str(RUNTIME), "-B", str(GROUP / "trial.py"), "prepare", self.task, ident],
                       check=True, stdout=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
        origin = previous / "work" if previous else Path("work")
        shutil.copytree(origin, public / "work", symlinks=True, dirs_exist_ok=True)
        if self.arm == "O1":
            descriptor, path = self.relative_socket(public / "evidence", "proxy.sock")
            self.active_web = ExternalWeb(path, WebHandler)
            os.close(descriptor)
            threading.Thread(target=self.active_web.serve_forever, daemon=True).start()
        self.active_id, self.active_public = ident, public
        with (self.private / (ident + ".log")).open("x") as output:
            self.process = subprocess.Popen([str(RUNTIME), "-B", str(GROUP / "public_session.py"),
                                             "open", self.task, ident, case, "--method", self.arm],
                                            cwd=GROUP, stdin=subprocess.DEVNULL, stdout=output,
                                            stderr=subprocess.STDOUT, start_new_session=True)
        until = time.monotonic() + 70
        while not (public / "evidence" / "control.sock").is_socket():
            if self.process.poll() is not None or time.monotonic() >= until:
                raise RuntimeError("public simulator did not become ready")
            time.sleep(.1)
        self.log("simulator_ready", episode=ident, simulator_case=case)
        return self.exchange("describe", {})

    def stop_episode(self):
        if self.process is not None and self.process.poll() is None:
            try:
                self.exchange("finish", {})
            except (ValueError, OSError, RuntimeError):
                pass
            try:
                self.process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGTERM)
        if self.active_web is not None:
            self.active_web.shutdown()
            self.active_web.server_close()
            self.active_web = None

    def control(self, args):
        op = args.get("operation")
        fields = args.get("fields", {})
        if not isinstance(fields, dict) or {"op", "id"} & fields.keys():
            raise ValueError("Native fields must be a JSON object without transport keys.")
        if op == "practice_reset":
            if self.stage != "practice" or self.practice == 12:
                raise ValueError("no practice reset available")
            self.practice += 1
            return self.start_episode("practice")
        if op == "start":
            if self.stage != "practice":
                raise ValueError("the delivery episode cannot be reset")
            self.stage = "formal"
            self.deadline = time.monotonic() + 1800
            data = self.start_episode(self.case)
            outcome = GROUP / "formal-runs" / self.task / self.arm / self.case / self.active_id / "trial.json"
            atomic(self.private / "formal-evidence.json", {"path": str(outcome)})
            return data
        if op not in OPERATIONS:
            raise ValueError("Unknown public operation.")
        if op == "describe" and (self.process is None or self.process.poll() is not None):
            return {"stage": self.stage, "practice_runs_left": 12 - self.practice,
                    "channel": "Open an episode to discover active ROS 2 or Unitree SDK2 endpoints."}
        result = self.exchange(op, fields)
        if isinstance(result, dict) and result.get("jpeg") and isinstance(result["jpeg"], dict):
            # The SDK2 frame is already a public JPEG.
            raw = result.pop("jpeg")["data"]
            decoded = Image.open(io.BytesIO(base64.b64decode(raw)))
            encoded = io.BytesIO()
            decoded.save(encoded, format="PNG")
            result["images"] = {"onboard": base64.b64encode(encoded.getvalue()).decode()}
        if isinstance(result, dict) and result.get("encoding") in {"rgb8", "bgr8"} and isinstance(result.get("data"), dict):
            raw = base64.b64decode(result.pop("data")["data"])
            coding = result["encoding"][:3].upper()
            if coding == "BGR":
                image = Image.frombytes("RGB", (result["width"], result["height"]), raw, "raw", "BGR", result["step"])
            else:
                image = Image.frombytes("RGB", (result["width"], result["height"]), raw, "raw", "RGB", result["step"])
            encoded = io.BytesIO()
            image.save(encoded, format="PNG")
            result["images"] = {"onboard": base64.b64encode(encoded.getvalue()).decode()}
        self.log("control_request", operation=op)
        return result if isinstance(result, dict) else {"value": result}

    def snapshot_sources(self):
        import hashlib

        if self.task != "H07":
            return
        work = self.active_public / "work" if self.active_public else Path("work")
        versions = self.private / "source-versions"
        versions.mkdir(exist_ok=True)
        files = {}
        for path in sorted(work.rglob("*")):
            if path.is_symlink() or not path.is_file() or path.suffix not in {".py", ".sh", ".c", ".cc", ".cpp", ".rs"}:
                continue
            if path.stat().st_size > 262144:
                continue
            raw = path.read_bytes()
            digest = hashlib.sha256(raw).hexdigest()
            location = versions / digest
            if not location.exists():
                location.write_bytes(raw)
            files[str(path.relative_to(work))] = digest
        self.log("source_snapshot", files=files)

    def request(self, name, args):
        if name == "shell" and self.arm in {"O1", "O2"} and self.stage != "closed":
            if self.process is not None and self.process.poll() is None:
                self.log("shell", command=args.get("command"))
                result = self.exchange("shell.run", {"command": args.get("command")})
                self.snapshot_sources()
                return result
            if self.active_public:
                local = Path("work")
                target = self.active_public / "work"
                if local.is_symlink() and local.resolve() != target:
                    local.unlink()
                if not local.is_symlink():
                    if local.exists():
                        local.rename("initial-work")
                    local.symlink_to(target, target_is_directory=True)
            return super().request(name, args)
        return super().request(name, args)

    def finish(self, reason):
        if self.stage == "closed":
            return
        self.stop_episode()
        self.log("broker_closed", reason=reason)
        atomic(self.private / "broker-status.json", {"reason": reason, "phase": self.stage,
                                                     "practice_resets": self.practice})
        self.stage = "closed"
        self.deadline = time.monotonic() + 300


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("directory", type=Path)
    cli.add_argument("--arm", choices=("O1", "O2", "C1"), required=True)
    cli.add_argument("--case", required=True)
    cli.add_argument("--resume-practice", action="store_true")
    args = cli.parse_args()
    if not args.resume_practice:
        args.directory.mkdir(mode=0o700)
    os.chdir(args.directory)
    seat = LocoSeat(args.arm, args.case, args.directory.name, resume=args.resume_practice)
    try:
        seat.serve()
    finally:
        if seat.stage != "closed":
            seat.finish("broker_failure")


if __name__ == "__main__":
    main()
