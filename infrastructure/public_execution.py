"""Public program mounts; the trusted launcher is outside this boundary.

This is not a replacement for restricting the remote host-shell principal.
Programs share the launcher's ROS/DDS network; independent practice supplies
its own loopback network namespace.
"""
from __future__ import annotations
import os
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
RUNTIME_KEYS = ("ROS_DOMAIN_ID", "G1_SDK_DOMAIN_ID", "GO2_SDK_DOMAIN_ID",
                "ROBOT_TASK_RUN", "ROBOT_PROGRAM_EVIDENCE", "RMW_IMPLEMENTATION")

def runtime_prefix():
    prefix = Path(sys.executable).resolve().parent.parent
    if not (prefix / "setup.sh").is_file():
        raise RuntimeError("Use the project's ROS Python runtime")
    return prefix

def base_command(prefix, *, private_network, gpu=False):
    executable = shutil.which("bwrap")
    if not executable:
        raise RuntimeError("Bubblewrap unavailable; no unsandboxed fallback")
    prefix = Path(prefix)
    cmd = [executable, "--unshare-user", "--unshare-pid", "--unshare-ipc",
           "--unshare-uts", "--die-with-parent", "--clearenv", "--cap-drop", "ALL"]
    if private_network:
        cmd += ["--unshare-net"]
    for p in ("/usr", "/bin", "/lib", "/lib64", "/sbin"):
        if Path(p).exists():
            cmd += ["--ro-bind", p, p]
    cmd += ["--proc", "/proc", "--dev", "/dev", "--tmpfs", "/dev/shm",
            "--tmpfs", "/tmp", "--dir", "/tmp/oce-home"]
    for p in ("/etc/ld.so.cache", "/etc/ld.so.conf", "/etc/ld.so.conf.d",
              "/etc/passwd", "/etc/group", "/etc/nsswitch.conf", "/etc/hosts",
              "/etc/localtime", "/etc/glvnd"):
        if Path(p).exists():
            cmd += ["--ro-bind", p, p]
    cmd += ["--ro-bind", str(prefix), str(prefix),
            "--setenv", "HOME", "/tmp/oce-home",
            "--setenv", "PATH", str(prefix / "bin") + ":/usr/bin:/bin",
            "--setenv", "CONDA_PREFIX", str(prefix),
            "--setenv", "LANG", "C.UTF-8",
            "--setenv", "OPENBLAS_NUM_THREADS", "1",
            "--setenv", "OMP_NUM_THREADS", "1",
            "--setenv", "PYTHONDONTWRITEBYTECODE", "1"]
    if gpu:
        for device in sorted(Path("/dev").glob("nvidia*")):
            if device.is_char_device():
                cmd += ["--dev-bind", str(device), str(device)]
        if Path("/dev/dri").exists():
            cmd += ["--dev-bind", "/dev/dri", "/dev/dri"]
    return cmd

def real_directory(path, parent):
    path = Path(path)
    if path.is_symlink() or not path.is_dir() or not path.resolve().is_relative_to(parent):
        raise ValueError("Invalid public directory: " + str(path))
    return path.resolve()

def controller_command(workspace, argv, env, *, gpu=False, root=ROOT):
    root = Path(root).resolve()
    ws = Path(workspace).resolve()
    if ws.parent.parent != root / "workspaces":
        raise ValueError("Not a current public workspace")
    if not argv:
        raise ValueError("Missing program")
    cmd = base_command(runtime_prefix(), private_network=False, gpu=gpu)
    if env.get("OCE_PRIVATE_PRACTICE_NAMESPACE") == "1":
        # The outer practice namespace owns an empty private /dev/shm.
        cmd.remove("--unshare-ipc")
        index = cmd.index("/dev/shm")
        cmd[index-1:index+1] = ["--bind", "/dev/shm", "/dev/shm"]
    cmd += ["--ro-bind", str(ws), str(ws)]
    for name in ("work", "evidence"):
        p = real_directory(ws / name, ws)
        cmd += ["--bind", str(p), str(p)]
    for name in ("skills", "artifact_store"):
        p = real_directory(root / name, root)
        cmd += ["--ro-bind", str(p), str(p)]
    for name in ("sdk", "sdk_deps"):
        p = ws / name
        if p.exists():
            target = p.resolve()
            if not target.is_relative_to(root / "robots") or not target.is_dir():
                raise ValueError("SDK mount is outside public robot resources")
            cmd += ["--ro-bind", str(target), str(target)]
    cmd += ["--ro-bind", str(root / "infrastructure/public_env.sh"), str(root / "env.sh")]
    for key in RUNTIME_KEYS:
        if key in env:
            cmd += ["--setenv", key, str(env[key])]
    cmd += ["--chdir", str(ws), "--", "/bin/bash", "-c",
            'source ./env.sh || exit 1; exec "$@"', "public-program", *map(str, argv)]
    return cmd
