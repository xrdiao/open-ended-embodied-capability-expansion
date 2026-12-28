"""One non-scoring X02 practice packet delivered through approved RD."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

root = Path(__file__).resolve().parent
os.chdir(root)
sys.path.insert(0, str(root.parent / "impl"))
from oce_relay_mailbox import write_once

identifier, raw = sys.argv[1:]
allowed = {"0001": "describe", "0002": "practice_reset", "0003": "state"}
if identifier not in allowed:
    raise ValueError("Unknown practice packet.")
packet = json.loads(raw)
if (set(packet) != {"id", "nonce", "operation"} or packet["id"] != identifier
        or packet["operation"] != allowed[identifier]
        or not packet["nonce"].startswith("oce-4422-x02-")
        or len(packet["nonce"]) > 75
        or (root / "sim/formal").exists()):
    raise ValueError("Only the isolated practice contract is accepted.")
digest = hashlib.sha256(raw.encode()).hexdigest()
inbox = root / f"request-{identifier}.json"
outbox = root / f"response-{identifier}.json"
if inbox.exists() and inbox.read_bytes() != raw.encode():
    raise ValueError("The existing packet has a different digest.")
if outbox.exists():
    print(outbox.read_text(), end="")
    raise SystemExit(0)
if not write_once(inbox, raw.encode()):
    raise RuntimeError("Prior packet committed without a reply. No replay.")
now = time.time()
client = root.parent.parent / "manip/public/control.py"
completed = subprocess.run(
    [sys.executable, "-B", str(client), "--socket", "public.sock", packet["operation"]],
    check=True, capture_output=True, text=True, timeout=30,
)
result = {"packet_sha256": digest, "id": identifier, "nonce": packet["nonce"],
          "operation": packet["operation"], "result": json.loads(completed.stdout),
          "sysu_processed_unix": now, "practice_only": not (root / "sim/formal").exists()}
data = json.dumps(result, ensure_ascii=False) + "\n"
if not write_once(outbox, data.encode()):
    raise RuntimeError("Reply already exists.")
print(data, end="")
