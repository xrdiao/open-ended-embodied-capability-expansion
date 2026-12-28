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
DEVICE = {
    "name": "device",
    "description": "Use the device.",
    "inputSchema": {
        "type": "object",
        "properties": {
            "operation": {"type": "string", "enum": ["shell", "robot", "result", "submit"]},
            "request": {"type": "string", "pattern": "^[a-zA-Z0-9_-]{1,48}$"},
            "command": {"type": "string", "maxLength": 48000},
        },
        "required": ["operation", "request"],
        "additionalProperties": False,
    },
}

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
           "--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp", "--bind", str(session), "/session",
           "--ro-bind", str(workspace), "/scene", "--chdir", "/scene",
           "--setenv", "HOME", str(home), "--setenv", "CODEX_HOME", "/session",
           "--setenv", "PATH", "/usr/bin:/bin"]
    mounts = [*map(Path, ("/usr", "/etc", "/lib", "/lib64", "/bin")), exe,
              exe.parent / "codex-code-mode-host", exe.parent / "rg",
              guard / "launch.py", guard / "role", proxy]
    for path in mounts:
        cmd.extend(("--ro-bind", str(path), str(path)))
    if online:
        work=workspace.parent/'work' if workspace.name=='check02' else base/'scratch'/workspace.name/'work'
        work.mkdir(exist_ok=True)
        i=cmd.index('/scene')
        cmd[i-2:i]=['--bind',str(work)]
        cmd+=['--ro-bind',str(Path('/etc/resolv.conf').resolve()),str(Path('/etc/resolv.conf').resolve()),'--ro-bind',str((base/'.venv').resolve()),'/runtime','--symlink','/scene','/work','--setenv','PATH','/runtime/bin:/usr/bin:/bin','--setenv','PIP_DISABLE_PIP_VERSION_CHECK','1','--setenv','LANG','C.UTF-8','--setenv','OPENBLAS_NUM_THREADS','1','--setenv','OMP_NUM_THREADS','1']
    cmd = cmd + ["--ro-bind", str(home / ".codex/auth.json"), "/session/auth.json",
                  "/usr/bin/python3", str(guard / "launch.py"), "codex", "app-server",
                  "--disable", "shell_tool", "--disable", "multi_agent_v2", "--disable", "plugins",
                  "--disable", "remote_plugin", "--disable", "apps", "--disable", "code_mode",
                  "--disable", "code_mode_only", "-c", 'web_search="live"',
                  "-c", 'model_reasoning_effort="high"']

    if online:
        i=cmd.index('--disable')
        cmd[i:cmd.index('-c',i)]=[]
        cmd+=['--enable','shell_tool','--disable','multi_agent_v2']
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
            "allowProviderModelFallback": False, "dynamicTools": [DEVICE], **({"developerInstructions":RULE} if RULE else {}),
        })
        self.thread = result["thread"]["id"]
        actual = {key: result.get(key) for key in (*SETTINGS, "instructionSources", "cwd", "modelProvider")}
        self.log({"type": "thread", "settings": actual, "thread": self.thread,
                  "version": version, "host": socket.gethostname(),
                  "rule_sha256":hashlib.sha256(RULE.encode()).hexdigest(),"device_sha256":hashlib.sha256(DEVICE["description"].encode()).hexdigest(),"task_sha256": hashlib.sha256(goal.encode()).hexdigest()})
        expected_sources = ["/scene/AGENTS.md"] if group == "A2" else []
        if any(actual[key] != value for key, value in SETTINGS.items()):
            raise RuntimeError(f"Native settings diverged: {actual}")
        if actual["cwd"] != "/scene" or actual["instructionSources"] != expected_sources:
            raise RuntimeError(f"Unexpected project instructions: {actual}")
        if probe:
            self.checking=True
            answer="OCE_READY_42"
            check=self.turn("Reply exactly "+answer+". No other text, no tools.")
            if check["status"]!="completed" or self.answer.strip()!=answer or self.calls:
                return dict(check, status="probe_failed", settings=actual)
            return dict(check,status="verified",settings=actual,reply=answer)
        return self.turn(goal)

    def tool(self, event, turn):
        params = event["params"]
        if params["threadId"] != self.thread or params["turnId"] != turn:
            raise RuntimeError("Device request belongs to another session")
        if params["tool"] != "device":
            raise RuntimeError(f"Unexpected tool {params['tool']}")
        self.calls += 1
        index = f"{self.calls:04d}"
        save(self.channel / f"request-{index}.json", params["arguments"])
        response = self.channel / f"response-{index}.json"
        while not response.is_file():
            if (self.channel / "stop").exists():
                raise RuntimeError("Coordinator stopped while waiting for device")
            time.sleep(.2)
        data = json.loads(response.read_text())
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
            elif method in ("item/started","item/completed", "turn/completed", "thread/tokenUsage/updated", "error"):
                if method=="item/completed" and params.get("item",{}).get("type")=="agentMessage":
                    self.answer=params["item"].get("text","")
                self.log({"type": method, "params": params})
            if method == "turn/completed" and params["turn"]["id"] == turn:
                return {"status": params["turn"]["status"], "error": params["turn"].get("error"),
                        "thread": self.thread, "turn": turn, "calls": self.calls}

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("workspace", type=Path)
    parser.add_argument("channel", type=Path)
    parser.add_argument("group", choices=["A0", "A1", "A2"])
    parser.add_argument("--probe", action="store_true")
    args = parser.parse_args()
    launched=time.time()
    os.umask(0o077)
    args.channel.mkdir()
    workspace = args.workspace.resolve()
    session = args.channel.resolve() / "session"
    session.mkdir()
    goal = (workspace / "TASK.txt").read_text()
    with (args.channel / "native.stderr").open("w") as err:
        global ONLINE,RULE
        RULE=""
        if workspace.name in ('check01','check02'):ONLINE=workspace.name=='check02'
        else:
            cfg=json.loads((Path(__file__).resolve().parents[1]/'SEATS.json').read_text())['seats'][workspace.name]
            assert cfg['enabled'] and cfg['brief']==hashlib.sha256(goal.encode()).hexdigest()
            ONLINE=cfg['online']
            RULE=''
            DEVICE['description']=(workspace/'DEVICE.txt').read_text()
        DEVICE['inputSchema']['properties']['operation']['enum']=(['download'] if ONLINE else ['shell'])+['robot','result','submit']
        cmd = launch_command(workspace, session, ONLINE)
        process = subprocess.Popen(cmd, stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=err, text=True, bufsize=1)
        if not args.probe:
            from threading import Timer
            def cutoff():
                (args.channel/'stop').write_text('development wall budget elapsed')
                if process.poll() is None:process.terminate()
            timer=Timer(max(0,launched+cfg['seconds']-time.time()),cutoff)
            timer.daemon=True;timer.start()
        try:
            result = Native(process, args.channel).start(args.group, goal, args.probe)
        except Exception as error:
            result = {"status": "infrastructure_error", "error": str(error)}
            raise
        finally:
            if not args.probe:timer.cancel()
            save(args.channel / "terminal.json", result)
            process.terminate()
            process.wait(timeout=10)

if __name__ == "__main__":
    main()
