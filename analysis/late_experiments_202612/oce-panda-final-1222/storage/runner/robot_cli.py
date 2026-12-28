#!/usr/bin/python3 -B
"""Public Franka simulation channel. Read one operation JSON from standard input."""
import base64
import json
from pathlib import Path
import socket
import sys

HELP = '''Operations: observe, step.
Pass {"operation":"observe"} or {"operation":"step","actions":[[dx,dy,dz,drx,dry,drz,gripper], ...]} on stdin.
Actions are normalized OSC_POSE at 20 Hz in world axes. Translation unit=0.05 m, rotation unit=0.5 rad, gripper -1 opens, +1 closes.
Output includes 8D world pose/finger state, the two RGB PNGs encoded as base64, remaining_control_steps, episode_closed and rejected_actions.
--save-images writes the PNGs in the working directory instead of base64.
The robot starts fresh for every robot call; formal evaluation runs your frozen run.sh on each frozen start with the same interface.'''

if len(sys.argv) > 1 and sys.argv[1] in ("-h", "--help"):
    print(HELP)
    sys.exit(0)

request = json.load(sys.stdin)
with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
    connection.connect("/run/public/robot.sock")
    stream = connection.makefile("rwb")
    stream.write((json.dumps(request) + "\n").encode())
    stream.flush()
    reply = json.loads(stream.readline())
if not reply.get("ok"):
    print(json.dumps({"error": reply.get("error", "robot request failed")}, ensure_ascii=False))
    sys.exit(1)
result = reply["data"]
if "--save-images" in sys.argv:
    images = result.get("images", {})
    for name, value in tuple(images.items()):
        path = Path(name + ".png")
        path.write_bytes(base64.b64decode(value))
        images[name] = str(path)
print(json.dumps(result, ensure_ascii=False))
