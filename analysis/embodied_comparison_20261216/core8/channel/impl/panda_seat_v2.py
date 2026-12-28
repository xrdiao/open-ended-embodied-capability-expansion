#!/usr/bin/env python3
"""Serve one isolated Panda study seat using only public observations and commands."""
import argparse
import base64
from concurrent.futures import Future, ThreadPoolExecutor
import io
import json
import os
from pathlib import Path
import queue
import shutil
import socketserver
import subprocess
import threading
import time
import traceback
from urllib.parse import quote

import numpy as np
from PIL import Image

from evaluate import save_views, seed_process
from network import ExternalWeb, WebHandler
from scene import Scene
from verify_panda import compare_start

IMPL = Path(__file__).resolve().parent
CORE = IMPL.parents[1]
DEV_SECONDS = 3300
DELIVERY_SECONDS = 1800
PRACTICE_STARTS = range(5, 17)
ALLOWED_SUITES = ("libero_spatial", "libero_object")


def atomic(path, value):
    staged = path.with_suffix(".tmp")
    staged.write_text(json.dumps(value) + "\n")
    staged.replace(path)


class RobotHandler(socketserver.StreamRequestHandler):
    def handle(self):
        pending = Future()
        args = json.loads(self.rfile.readline(1024 * 1024))
        self.server.requests.put((args, pending))
        self.wfile.write((json.dumps(pending.result(timeout=150)) + "\n").encode())


class SocketServer(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True


class Seat:
    def __init__(self, args):
        self.args = args
        self.arm = args.arm
        self.suite = args.suite
        self.scene = None
        self.stage = "practice"
        self.practice_used = 0
        self.started = time.monotonic()
        self.deadline = self.started + DEV_SECONDS
        self.formal = None
        self.closed_reason = None
        self.private = Path("private")
        for path in ("public", "net", "work", "inbox", "outbox", "private"):
            Path(path).mkdir()
        shutil.copyfile(IMPL / "robot", "public/robot")
        Path("public/robot").chmod(0o755)
        shutil.copyfile(IMPL / "network.py", "public/network.py")
        shutil.copyfile(IMPL / "sandbox_boot.py", "public/sandbox_boot.py")
        self.trace = (self.private / "trajectory.jsonl").open("x", buffering=1)
        self.robot = SocketServer("public/robot.sock", RobotHandler)
        self.robot.requests = queue.Queue()
        threading.Thread(target=self.robot.serve_forever, daemon=True).start()
        if self.arm in {"O1", "C1"}:
            self.web = ExternalWeb("net/web.sock", WebHandler)
            threading.Thread(target=self.web.serve_forever, daemon=True).start()
        self.jobs = ThreadPoolExecutor(max_workers=1)

    def log(self, event, **data):
        self.trace.write(json.dumps({"event": event, "stage": self.stage, "time": time.time(), **data}) + "\n")

    def reset(self, index):
        if self.scene is not None:
            self.scene.close()
        seed = 20261215 + index
        seed_process(seed)
        self.scene = Scene(self.suite, 0, index, seed)
        if self.stage != "formal":
            self.log("reset", practice=self.practice_used, state=self.scene.state().tolist())
            return
        images = save_views(self.scene, self.private / "rgb", "initial")
        frozen = json.loads((CORE / "panda-freeze" / f"{self.suite}-0-{index}" / "result.json").read_text())
        self.formal = {
            "suite": self.suite, "task": 0, "init_index": index, "seed": seed,
            "host": os.uname().nodename, "language": self.scene.language,
            "physical_budget": self.scene.budget, "initial_images": images,
            "init_file_state_sha256": self.scene.init_file_state_sha256,
            "fixed_state_sha256": self.scene.fixed_state_sha256,
            "start_state_sha256": self.scene.start_state_sha256,
            "initial_robot_state": self.scene.state().tolist(),
            "physics": {"control_hz": self.scene.env.env.control_freq, "mujoco_timestep_s":
                        float(self.scene.sim.model.opt.timestep), "controller": "OSC_POSE", "warmup_steps": 10},
        }
        compare_start(frozen, self.formal)
        np.savez_compressed(self.private / "initial-sim-state.npz", fixed=self.scene.fixed_state_vector,
                            warm=self.scene.start_state_vector)
        self.log("initial", **self.formal, success_predicate=self.scene.success)

    def observation(self):
        if self.scene is None:
            if self.stage != "practice":
                return {"phase": self.stage}
            self.practice_used += 1
            self.reset(PRACTICE_STARTS[0])
        frames = {}
        for camera, pixels in self.scene.images().items():
            buffer = io.BytesIO()
            Image.fromarray(pixels).save(buffer, format="PNG")
            frames[camera] = base64.b64encode(buffer.getvalue()).decode()
        return {"phase": self.stage, "state": self.scene.state().tolist(),
                "remaining_control_steps": self.scene.budget - self.scene.steps,
                "practice_resets_remaining": len(PRACTICE_STARTS) - self.practice_used,
                "remaining_seconds": max(0, round(self.deadline - time.monotonic())),
                "episode_closed": self.scene.success or self.scene.steps == self.scene.budget,
                "images": frames}

    def control(self, args):
        operation = args.get("operation")
        if operation == "observe":
            return self.observation()
        if self.stage == "closed":
            raise ValueError("delivery has ended")
        if operation == "practice_reset":
            if self.stage != "practice" or self.practice_used == len(PRACTICE_STARTS):
                raise ValueError("no practice reset available")
            self.practice_used += 1
            self.reset(PRACTICE_STARTS[self.practice_used - 1])
        elif operation == "start":
            if self.stage != "practice" or self.args.probe:
                raise ValueError("delivery episode cannot be reset")
            self.stage = "formal"
            self.deadline = time.monotonic() + DELIVERY_SECONDS
            self.reset(self.args.index)
        elif operation == "step":
            if self.scene is None:
                self.observation()
            actions = np.asarray(args.get("actions", []), dtype=float)
            if actions.ndim != 2 or actions.shape[1] != 7 or not len(actions):
                raise ValueError("expected one or more seven-component actions")
            if len(actions) > self.scene.budget - self.scene.steps:
                raise ValueError("action list exceeds remaining control steps")
            if not np.isfinite(actions).all() or np.max(np.abs(actions)) > 1:
                raise ValueError("actions must be finite numbers within [-1,1]")
            if self.scene.success or self.scene.steps == self.scene.budget:
                raise ValueError("episode already closed")
            for action in actions:
                if self.scene.success or self.scene.steps == self.scene.budget:
                    break
                self.scene.step(action)
                self.log("control", step=self.scene.steps, applied=action.tolist(),
                         state=self.scene.state().tolist(), success_predicate=self.scene.success)
            if self.stage == "formal" and (self.scene.success or self.scene.steps == self.scene.budget):
                self.finish("success" if self.scene.success else "physical_budget")
        elif operation == "finish":
            self.finish("submitted" if self.stage == "formal" else "closed_before_delivery")
        else:
            raise ValueError("unknown robot operation")
        return self.observation()

    def finish(self, reason):
        if self.stage == "closed":
            return
        self.closed_reason = reason
        payload = {"arm": self.arm, "reason": reason, "status": "complete" if self.formal else "not_started",
                   "practice_episodes": self.practice_used, "elapsed_seconds": time.monotonic() - self.started,
                   "success": None}
        if self.formal is not None:
            save_views(self.scene, self.private / "rgb", "final")
            payload.update(**self.formal, success=bool(self.scene.success), physical_steps=self.scene.steps)
        self.log("result", **payload)
        atomic(self.private / "result.json", payload)
        self.stage = "closed"
        self.deadline = time.monotonic() + 300

    def sandbox(self, command, seconds, network):
        if not isinstance(command, str) or not command.strip() or len(command.encode()) > 96000:
            raise ValueError("expected a shell command, at most 96000 bytes")
        args = ["bwrap", "--unshare-user", "--unshare-net", "--unshare-pid", "--unshare-ipc",
                "--unshare-uts", "--die-with-parent", "--clearenv", "--proc", "/proc", "--dev", "/dev",
                "--tmpfs", "/tmp", "--dir", "/run", "--ro-bind", str(Path("public").resolve()), "/run/public",
                "--ro-bind", str(Path("public").resolve()), "/run/tools",
                "--bind", str(Path("work").resolve()), "/work", "--chdir", "/work",
                "--setenv", "HOME", "/work", "--setenv", "PATH", "/run/public:/usr/bin:/bin",
                "--setenv", "OMP_NUM_THREADS", "2", "--setenv", "OPENBLAS_NUM_THREADS", "2"]
        for path in ("/usr", "/lib", "/lib64", "/bin", "/etc/ssl", "/etc/ld.so.cache"):
            if Path(path).exists():
                args.extend(("--ro-bind", path, path))
        if network:
            args.extend(("--ro-bind", str(Path("net").resolve()), "/run/net"))
        with (self.private / "shell-output.log").open("ab") as output:
            offset = output.tell()
            process = subprocess.Popen(args + ["--", "/usr/bin/python3", "-B", "/run/tools/sandbox_boot.py", command],
                                       stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT)
            try:
                code = process.wait(timeout=min(seconds, max(1, self.deadline - time.monotonic())))
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
                return {"exit_code": 124, "output": "Command deadline reached."}
        with (self.private / "shell-output.log").open("rb") as file:
            file.seek(offset)
            contents = file.read(24001)
        return {"exit_code": code, "output": contents[:24000].decode("utf-8", "replace"),
                "truncated": len(contents) > 24000}

    def request(self, name, args):
        if name == "robot":
            return self.control(args)
        if self.stage == "closed":
            raise ValueError("delivery has ended")
        if name == "shell" and self.arm in {"O1", "O2"}:
            self.log("shell", command=args.get("command"), seconds=args.get("seconds", 60))
            return self.sandbox(args.get("command"), int(args.get("seconds", 60)), self.arm == "O1")
        if name == "public_web" and self.arm in {"O1", "C1"}:
            url = args.get("url") or "https://www.google.com/search?q=" + quote(args.get("query", ""))
            if not url.startswith(("https://", "http://")):
                raise ValueError("public web URLs must use HTTP or HTTPS")
            from shlex import quote as shell_quote
            self.log("public_web", url=url)
            return self.sandbox("curl -q -LsS --max-time 30 --proto '=http,https' --proto-redir '=http,https' "
                                "-- " + shell_quote(url) + " | head -c 23500", 35, True)
        raise ValueError("operation unavailable in this session")

    def deliver(self, call, dest, name, args, native):
        try:
            data = self.request(name, args)
        except ValueError as error:
            data = {"error": str(error)}
        except Exception:
            self.log("infrastructure_error", detail=traceback.format_exc())
            data = {"error": "Simulator service error."}
        if native:
            images = data.pop("images", {})
            content = [{"type": "inputText", "text": json.dumps(data)}]
            content.extend({"type": "inputImage", "imageUrl": "data:image/png;base64," + value}
                           for value in images.values())
            atomic(dest, {"success": "error" not in data and data.get("exit_code", 0) == 0,
                          "contentItems": content})
        else:
            call.set_result(data)

    def serve(self):
        accepted = {path.name.replace("response-", "request-") for path in Path("outbox").glob("response-*.json")}
        while time.monotonic() < self.deadline or self.stage != "closed":
            if time.monotonic() >= self.deadline and self.stage != "closed":
                self.finish("wall_budget")
            for path in sorted(Path("inbox").glob("request-*.json")):
                if path.name in accepted:
                    continue
                accepted.add(path.name)
                value = json.loads(path.read_text())
                name = value["tool"]
                args = value["arguments"]
                dest = Path("outbox") / path.name.replace("request-", "response-")
                if name == "robot":
                    self.deliver(None, dest, name, args, True)
                else:
                    self.jobs.submit(self.deliver, None, dest, name, args, True)
            while True:
                try:
                    args, pending = self.robot.requests.get_nowait()
                except queue.Empty:
                    break
                self.deliver(pending, None, "robot", args, False)
            if Path("stop").exists() and self.stage != "closed":
                self.finish("solver_ended")
            if Path("stop").exists() and self.stage == "closed":
                break
            time.sleep(0.08)
        if self.scene is not None:
            self.scene.close()
        self.trace.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--arm", choices=["O1", "O2", "C1"], required=True)
    parser.add_argument("--suite", choices=ALLOWED_SUITES, required=True)
    parser.add_argument("--index", type=int, choices=range(5), required=True)
    parser.add_argument("--probe", action="store_true")
    args = parser.parse_args()
    args.directory.mkdir(mode=0o700)
    os.chdir(args.directory)
    Seat(args).serve()


if __name__ == "__main__":
    main()
