#!/usr/bin/env python3
"""Start a reproducible shell inside the seat filesystem and network namespace."""
import os
import subprocess
import sys
import time

if os.path.exists("/run/net/web.sock"):
    port = "31984"
    web = subprocess.Popen([sys.executable, "-B", "-c",
        "import sys; sys.path.insert(0, '/run/tools'); from network import run_local; run_local(31984)"])
    time.sleep(0.15)
    for key in ("http_proxy", "https_proxy", "HTTP_PROXY", "HTTPS_PROXY", "ALL_PROXY"):
        os.environ[key] = f"http://127.0.0.1:{port}"
try:
    sys.exit(subprocess.call(["/bin/bash", "--noprofile", "--norc", "-c", sys.argv[1]]))
finally:
    if os.path.exists("/run/net/web.sock"):
        web.terminate()
