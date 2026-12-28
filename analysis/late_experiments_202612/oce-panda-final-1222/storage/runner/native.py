"""Native Codex app-server session and its local dynamic-device callback."""
import hashlib
import json
import os
from pathlib import Path
from queue import Empty, Queue
import re
import socket
import subprocess
from threading import Thread
import time
import traceback

from common import append, save
from device import stop

MODEL = "gpt-6.2-sol"
SETTINGS = {"model": MODEL, "reasoningEffort": "high", "serviceTier": "default"}
DEVICE = {
    "name": "device",
    "description": ("Authorized Franka Panda simulator on lihe. shell runs Bash in persistent /work (also mounted read-only at /scene). Supply a unique request ID each time. Optional images returns up to 4 PNG or JPEG files from /work after command completion. Each robot "
                    "request starts a fresh practice episode and runs Bash with it. The public robot "
                    "interface is /run/public/robot and /run/public/INTERFACE.md. If a receipt is pending, "
                    "use result with the original request ID. submit freezes your delivery."),
    "inputSchema": {
        "type": "object",
        "properties": {
            "operation": {"type": "string", "enum": ["shell", "robot", "result", "submit"]},
            "request": {"type": "string", "pattern": "^[a-zA-Z0-9_-]{1,48}$"},
            "command": {"type": "string", "maxLength": 24000},
            "images": {"type":"array","items":{"type":"string"},"maxItems":4},
        },
        "required": ["operation", "request"],
        "additionalProperties": False,
    },
}
QUOTA = re.compile(
    r'usage[_ -]?limit|quota|rate[_ -]?limit|insufficient[_ -]?credits|usage cap|budget exceeded', re.I)


def launch_command(workspace, session, *, config_probe=False):
    home = Path.home()
    guard = home / ".local/share/app-netguard"
    proxy = Path(f"/run/user/{os.getuid()}/app-netguard/proxy.sock")
    exe = max((home / ".vscode/extensions").glob("openai.chatgpt-*/bin/linux-x86_64/codex"),
              key=lambda path: path.stat().st_mtime)
    cmd = ["/usr/bin/bwrap", "--unshare-user", "--unshare-pid", "--die-with-parent", "--clearenv",
           "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp", "--bind", str(session), "/session",
           "--ro-bind", str(workspace), "/scene", "--chdir", "/scene",
           "--setenv", "HOME", str(home), "--setenv", "CODEX_HOME", "/session",
           "--setenv", "PATH", "/usr/bin:/bin", "--setenv", "LANG", "C.UTF-8"]
    mounts = [*map(Path, ("/usr", "/lib", "/lib64", "/bin")), exe,
              exe.parent / "codex-code-mode-host", exe.parent / "rg"]
    if not config_probe:
        mounts += [guard / "launch.py", guard / "role", proxy, Path("/etc/ssl/certs"),
                   Path("/etc/alternatives"), Path("/etc/ld.so.cache")]
    for path in mounts:
        cmd.extend(("--ro-bind", str(path), str(path)))
    if config_probe:
        cmd += [str(exe), "app-server"]
    else:
        cmd += ["--ro-bind", str(home / ".codex/auth.json"), "/session/auth.json",
                "/usr/bin/python3", "-B", str(guard / "launch.py"), "codex", "app-server"]
    return cmd + [
        "--disable", "shell_tool", "--disable", "multi_agent_v2", "--disable", "plugins",
        "--disable", "remote_plugin", "--disable", "apps", "--disable", "code_mode",
        "--disable", "code_mode_only", "-c", 'web_search="live"',
        "-c", 'model_reasoning_effort="high"',
    ]


class Native:
    def __init__(self, process, channel, device):
        self.process, self.channel, self.device = process, channel, device
        self.queue = Queue()
        self.sequence = 0
        self.calls = 0
        self.thread = None
        self.usage = None
        self.last_error = None
        self.turn = None
        self.no_device_until = time.time() + 600
        Thread(target=self.receive, daemon=True).start()

    def receive(self):
        with (self.channel / "app-server.stdout.jsonl").open("w", buffering=1) as stream:
            for line in self.process.stdout:
                stream.write(line)
                try:
                    event = json.loads(line)
                except json.JSONDecodeError:
                    continue
                self.queue.put(event)
        self.queue.put(None)

    def send(self, event):
        append(self.channel / "app-server.input.jsonl", rpc=event)
        self.process.stdin.write(json.dumps(event, ensure_ascii=False) + "\n")
        self.process.stdin.flush()

    def next(self, timeout=None):
        while True:
            if self.device is not None and time.time() >= (self.device.deadline or self.no_device_until):
                raise TimeoutError("solve_deadline" if self.device.deadline else "no_device_timeout")
            try:
                event = self.queue.get(timeout=timeout or .25)
            except Empty:
                if timeout is not None:
                    raise TimeoutError("app-server RPC timeout") from None
                continue
            if event is None:
                raise RuntimeError("Native app server closed before terminal event")
            method, params = event.get("method"), event.get("params", {})
            if method == "thread/tokenUsage/updated" and params.get("threadId") == self.thread:
                self.usage = params.get("tokenUsage")
                save(self.channel / "usage.json", self.usage)
            elif method == "account/rateLimits/updated":
                save(self.channel / "rate-limits.json", params)
            elif method == "error" and not params.get("willRetry"):
                self.last_error = params.get("error")
            return event

    def rpc(self, method, args):
        self.sequence += 1
        self.send({"id": self.sequence, "method": method, "params": args})
        while True:
            event = self.next(25)
            if event.get("id") == self.sequence and "method" not in event:
                if "error" in event:
                    raise RuntimeError(f"{method}: {event['error']}")
                return event["result"]

    def start(self, group, goal, config_probe):
        version = self.rpc("initialize", {
            "clientInfo": {"name": "oce_storage_local", "version": "1.0"},
            "capabilities": {"experimentalApi": True},
        })
        self.send({"method": "initialized"})
        result = self.rpc("thread/start", {
            "model": MODEL, "serviceTier": "default", "ephemeral": False, "cwd": "/scene",
            "approvalPolicy": "never", "sandbox": "read-only",
            "allowProviderModelFallback": False, "dynamicTools": [DEVICE],
        })
        self.thread = result["thread"]["id"]
        actual = {key: result.get(key) for key in (*SETTINGS, "instructionSources", "cwd", "modelProvider")}
        expected_sources = ["/scene/AGENTS.md"] if group == "A2" else []
        verified = (
            all(actual[key] == value for key, value in SETTINGS.items())
            and actual["cwd"] == "/scene" and actual["instructionSources"] == expected_sources
            and actual["modelProvider"] == "openai"
        )
        save(self.channel / "identity.json", {
            "thread": self.thread, "host": socket.gethostname(), "settings": actual, "verified": verified,
            "version": version, "task_sha256": hashlib.sha256(goal.encode()).hexdigest(),
        })
        if not verified:
            raise RuntimeError(f"Unexpected native settings: {actual}")
        if config_probe:
            return {"status": "verified_config"}
        start=time.time()
        self.device.deadline=start+3600
        save(self.device.logs/'budget.json',dict(start=start,deadline=self.device.deadline))
        return self.run_turn(goal)

    def tool(self, event):
        params = event["params"]
        if params["threadId"] != self.thread or params["turnId"] != self.turn or params["tool"] != "device":
            raise RuntimeError("Unexpected tool request identity")
        self.calls += 1
        index = f"{self.calls:04d}"
        save(self.channel / f"request-{index}.json", params["arguments"])
        response = self.device.call(params["arguments"])
        save(self.channel / f"response-{index}.json", response)
        import base64
        items=[{"type": "inputText", "text": json.dumps(response, ensure_ascii=False)}]
        if not response.get('pending') and self.device.work.is_dir() and (not self.device.active or not self.device.active.is_alive()):
            for name in (params['arguments'].get('images') or [])[:4]:
                try:
                    root=self.device.work
                    path=(root/str(name).removeprefix('/work/')).resolve()
                    if not path.is_relative_to(root) or not path.is_file() or path.stat().st_size>2500000:continue
                    data=path.read_bytes()
                    mime='png' if data.startswith(b'\x89PNG') else 'jpeg' if data.startswith(b'\xff\xd8') else None
                    if mime:items.append(dict(type='inputImage',imageUrl='data:image/'+mime+';base64,'+base64.b64encode(data).decode()))
                except Exception: pass
        self.send({"id": event["id"], "result": {
            "contentItems": items,
            "success": True,
        }})

    def run_turn(self, goal):
        result = self.rpc("turn/start", {
            "threadId": self.thread, "effort": "high", "serviceTierForTurn": "default",
            "input": [{"type": "text", "text": goal, "text_elements": []}],
        })
        self.turn = result["turn"]["id"]
        save(self.channel / "turn.json", {"turn": self.turn, "started": time.time(),
                                        "requested_reasoning": "high", "requested_tier": "default"})
        while True:
            event = self.next()
            method, params = event.get("method"), event.get("params", {})
            if method == "item/tool/call" and "id" in event:
                self.tool(event)
            elif "id" in event and method:
                self.send({"id": event["id"], "error": {"code": -32601, "message": "Unavailable"}})
            if method == "turn/completed" and params["turn"]["id"] == self.turn:
                return {"status": params["turn"]["status"], "error": params["turn"].get("error")}


def session(workspace, channel, group, device=None, *, goal=None, config_probe=False):
    channel.mkdir()
    private = channel / "session"
    private.mkdir()
    goal = goal if goal is not None else (workspace / "TASK.txt").read_text()
    result = None
    native = None
    with (channel / "native.stderr").open("w") as stderr:
        process = None
        try:
            process = subprocess.Popen(launch_command(workspace, private, config_probe=config_probe),
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=stderr, text=True, bufsize=1,
                start_new_session=True)
            native = Native(process, channel, device)
            result = native.start(group, goal, config_probe)
        except TimeoutError as error:
            status = str(error)
            result = {"status": status if status in {"solve_deadline", "no_device_timeout"}
                      else "infrastructure_error", "error": status}
        except Exception as error:
            (channel / "exception.log").write_text(traceback.format_exc())
            result = {"status": "infrastructure_error", "error": str(error)}
        finally:
            if native:
                result.update(thread=native.thread, turn=native.turn, calls=native.calls,
                              token_usage=native.usage)
                result["error"] = result.get("error") or native.last_error
            if result["status"] not in {"completed", "verified_config", "solve_deadline"} and (
                QUOTA.search(json.dumps(result.get("error"), ensure_ascii=False))
            ):
                result["status"] = "quota"
            save(channel / "terminal.json", result)
            stop(process)
    return result

