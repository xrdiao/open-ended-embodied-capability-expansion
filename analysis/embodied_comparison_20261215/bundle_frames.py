#!/usr/bin/env python3
"""Pack the paired control mailbox for file relay without changing its contents."""
import json
from pathlib import Path
import sys
import time
from zipfile import ZipFile

CAMERAS = ("agentview", "robot0_eye_in_hand")
FIELDS = ("status", "turn", "task", "robot", "state", "images",
          "remaining_control_steps", "previous_request_error")


def publish(path, packet):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(packet, ensure_ascii=False) + "\n")
    temp.replace(path)


def run(mailbox):
    previous = -1
    source = mailbox / "observation.json"
    while True:
        if source.is_file():
            value = json.loads(source.read_text())
            if value["status"] == "closed":
                publish(mailbox / "bundle-ready.json", {"status": "closed"})
                return
            turn = value["turn"]
            if turn > previous:
                path = mailbox / f"bundle-{turn:03d}.zip"
                temp = path.with_suffix(".tmp")
                with ZipFile(temp, "w") as archive:
                    public = {key: value[key] for key in FIELDS}
                    archive.writestr("observation.json", json.dumps(public, ensure_ascii=False))
                    for camera in CAMERAS:
                        name = f"{camera}-{turn:03d}.png"
                        if value["images"][camera] != name:
                            raise ValueError("Unexpected name in the public camera channel.")
                        archive.write(mailbox / name, arcname=name)
                temp.replace(path)
                publish(mailbox / "bundle-ready.json", {"status": "ready", "turn": turn})
                previous = turn
        time.sleep(0.2)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
