ONLINE=True
"""Launch one isolated lihe Codex solver and record its native events."""
import argparse
import hashlib
import json
import os
from pathlib import Path
from queue import Empty, Queue
import socket
import subprocess
from threading import Thread
import time

MODEL = "gpt-6.2-sol"
SETTINGS = {"model": MODEL, "reasoningEffort": "high", "serviceTier": "default"}
DEVICE={"name":"ros_shell","description":"Run a Bash command in the Panda ROS 2 Humble device environment. Same persistent /scene files as the regular shell. Only this shell connects to the ROS domain. See ROBOT.md for the public hardware interface. Ordinary shell and this shell have separate /tmp.","inputSchema":{"type":"object","properties":{"command":{"type":"string"}},"required":["command"],"additionalProperties":False}}

def save(path, data):
    scratch = path.with_suffix(".tmp")
    scratch.write_text(json.dumps(data, ensure_ascii=False) + "\n")
    scratch.replace(path)

def launch_command(workspace, session, online):
    base=Path(__file__).resolve().parents[1]
    if online:
        (session/'config.toml').write_text("""default_permissions = "solver"
[permissions.solver.filesystem]
"/" = "read"
"/scene" = "write"
"/tmp" = "write"
"/session/auth.json" = "deny"
"/session/sessions" = "deny"
[permissions.solver.network]
enabled = true
""")
    home = Path.home()
    guard = home / ".local/share/app-netguard"
    proxy = Path(f"/run/user/{os.getuid()}/app-netguard/proxy.sock")
    exe = max((home / ".vscode/extensions").glob("openai.chatgpt-*/bin/linux-x86_64/codex"),
              key=lambda path: path.stat().st_mtime)
    cmd = ["/usr/bin/bwrap", "--unshare-pid", "--die-with-parent", "--clearenv",
           "--proc", "/proc", "--dev", "/dev", "--bind", str(workspace.parent/"terminal_tmp"), "/tmp", "--bind", str(session), "/session",
           "--ro-bind", str(workspace), "/scene", "--chdir", "/scene",
           "--setenv", "HOME", str(home), "--setenv", "CODEX_HOME", "/session",
           "--setenv", "PATH", "/usr/bin:/bin"]
    mounts = [*map(Path, ("/usr", "/etc", "/lib", "/lib64", "/bin")), exe,
              exe.parent / "codex-code-mode-host", exe.parent / "rg",
              guard / "launch.py", guard / "role", proxy]
    for path in mounts:
        cmd.extend(("--ro-bind", str(path), str(path)))
    if online:
        i=cmd.index('/scene')
        cmd[i-2:i]=['--bind',str(workspace)]
        cmd+=['--ro-bind','/opt/ros','/opt/ros','--setenv','LANG','C.UTF-8','--setenv','PIP_DISABLE_PIP_VERSION_CHECK','1']
    cmd = cmd + ["--ro-bind", str(home / ".codex/auth.json"), "/session/auth.json",
                  "/usr/bin/python3", str(guard / "launch.py"), "codex", "app-server",
                  "--disable", "shell_tool", "--disable", "multi_agent_v2", "--disable", "plugins",
                  "--disable", "remote_plugin", "--disable", "apps", "--disable", "code_mode",
                  "--disable", "code_mode_only", "-c", 'web_search="live"',
                  "-c", 'model_reasoning_effort="high"']

    if online:
        i=cmd.index('--disable')
        cmd[i:cmd.index('-c',i)]=[]
        cmd+=['--enable','shell_tool']
    else:cmd[cmd.index('web_search="live"')]='web_search="disabled"'
    return cmd

class Native:
    def __init__(self, process, channel):
        self.process, self.channel = process, channel
        self.queue = Queue()
        self.sequence = 0
        self.calls = 0
        self.thread = None
        self.answer = ""
        self.checking = False
        Thread(target=self.receive, daemon=True).start()

    def receive(self):
        for line in self.process.stdout:
            event = json.loads(line)
            self.queue.put(event)
        self.queue.put(None)

    def log(self, event):
        with (self.channel / "native.jsonl").open("a") as stream:
            stream.write(json.dumps({"at": time.time(), **event}, ensure_ascii=False) + "\n")

    def send(self, event):
        self.process.stdin.write(json.dumps(event, ensure_ascii=False) + "\n")
        self.process.stdin.flush()

    def next(self, timeout=1):
        while not (self.channel / "stop").exists():
            try:
                event = self.queue.get(timeout=timeout)
            except Empty:
                if timeout != 1:
                    raise
                continue
            if event is None:
                raise RuntimeError("Native app server closed before terminal event")
            return event
        raise RuntimeError("Coordinator stopped the isolated solver")

    def rpc(self, method, args):
        self.sequence += 1
        self.send({"id": self.sequence, "method": method, "params": args})
        while True:
            event = self.next(60)
            if event.get("id") == self.sequence and "method" not in event:
                if "error" in event:
                    raise RuntimeError(f"{method}: {event['error']}")
                return event["result"]

    def start(self, group, goal, probe):
        version = self.rpc("initialize", {
            "clientInfo": {"name": "oce_device", "version": "1.0"},
            "capabilities": {"experimentalApi": True},
        })
        self.send({"method": "initialized"})
        result = self.rpc("thread/start", {
            "model": MODEL, "serviceTier": "default", "ephemeral": False, "cwd": "/scene",
            "approvalPolicy": "never", **({"permissions":"solver"} if ONLINE else {"sandbox":"read-only"}), "useSearchMcp":False,
            "allowProviderModelFallback": False, "dynamicTools": [DEVICE],
        })
        self.thread = result["thread"]["id"]
        actual = {key: result.get(key) for key in (*SETTINGS, "instructionSources", "cwd", "modelProvider")}
        self.log({"type": "thread", "settings": actual, "thread": self.thread,
                  "version": version, "host": socket.gethostname(),
                  "task_sha256": hashlib.sha256(goal.encode()).hexdigest()})
        expected_sources = ["/scene/AGENTS.md"] if group == "A2" else []
        if any(actual[key] != value for key, value in SETTINGS.items()):
            raise RuntimeError(f"Native settings diverged: {actual}")
        if actual["cwd"] != "/scene" or actual["instructionSources"] != expected_sources:
            raise RuntimeError(f"Unexpected project instructions: {actual}")
        save(self.channel/"readback.json",dict(thread=self.thread,settings=actual,at=time.time(),version=version))
        if probe:
            self.checking=True
            answer="OCE_READY_42"
            check=self.turn("Reply exactly "+answer+". No other text, no tools.")
            if check["status"]!="completed" or self.answer.strip()!=answer or self.calls:
                return dict(check, status="probe_failed", settings=actual)
            return dict(check,status="verified",settings=actual,reply=answer)
        self.begin()
        return self.turn(goal)

    def tool(self, event, turn):
        params = event["params"]
        if params["threadId"] != self.thread or params["turnId"] != turn:
            raise RuntimeError("Device request belongs to another session")
        if params["tool"] != "ros_shell":
            raise RuntimeError(f"Unexpected tool {params['tool']}")
        self.calls += 1
        index = f"{self.calls:04d}"
        save(self.channel / f"request-{index}.json", params["arguments"])
        response = self.channel / f"response-{index}.json"
        data=self.ros(params["arguments"]["command"],index)
        save(response,data)
        self.send({"id": event["id"], "result": {
            "contentItems": [{"type": "inputText", "text": json.dumps(data, ensure_ascii=False)}],
            "success": True,
        }})

    def turn(self, goal):
        result = self.rpc("turn/start", {
            "threadId": self.thread, "effort": "high", "serviceTierForTurn": "default",
            "input": [{"type": "text", "text": goal, "text_elements": []}],
        })
        turn = result["turn"]["id"]
        self.log({"type": "turn_start", "turn": turn})
        while True:
            event = self.next()
            method, params = event.get("method"), event.get("params", {})
            if method == "item/tool/call" and "id" in event:
                self.log({"type": "tool", "params": params})
                if self.checking: raise RuntimeError("unexpected tool during validation")
                self.tool(event, turn)
            elif "id" in event and method:
                self.log({"type": "unsupported", "method": method})
                self.send({"id": event["id"], "error": {"code": -32601, "message": "Unavailable"}})
            elif method in ("item/completed", "turn/completed", "thread/tokenUsage/updated", "error"):
                if method=="item/completed" and params.get("item",{}).get("type")=="agentMessage":
                    self.answer=params["item"].get("text","")
                self.log({"type": method, "params": params})
            if method == "turn/completed" and params["turn"]["id"] == turn:
                return {"status": params["turn"]["status"], "error": params["turn"].get("error"),
                        "thread": self.thread, "turn": turn, "calls": self.calls}


