#!/usr/bin/env python3
"""Relay one public packet for an original core8 O1/O2 seat."""
import hashlib
import json
import os
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile
import time

from seat_admission import ROOT, SEAT, physical_processes


REQUEST = re.compile(r"request-\d{4,}\.json")


def read_record(path):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return None


def write_once(path, content):
    if path.exists():
        return False
    with NamedTemporaryFile("wb", dir=path.parent, delete=False) as stage:
        staged = Path(stage.name)
        stage.write(content)
    try:
        os.link(staged, path)
        return True
    except FileExistsError:
        return False
    finally:
        staged.unlink()


def closure_source(private):
    status_path = private / "broker-status.json"
    status = read_record(status_path)
    if status:
        reason = status.get("reason")
        if reason in {"wall_budget", "solver_ended"}:
            return status_path, reason

        recovery_path = private / "original-recovery.json"
        recovery = read_record(recovery_path)
        if (reason == "broker_failure" and recovery
                and recovery.get("same_native_seat") is True
                and recovery.get("original_broker_status") == status
                and recovery.get("controller_deadline_unix", float("inf")) <= time.time()):
            return recovery_path, reason
        return None

    # The Panda broker writes a final result before its normal reply period.
    result_path = private / "result.json"
    result = read_record(result_path)
    if result and result.get("status") in {"complete", "not_started"} and result.get("reason"):
        return result_path, result["reason"]
    return None


def recover_closed_reply(seat, request, response):
    if not request.is_file() or response.exists():
        return
    proof = closure_source(seat / "private")
    if not proof or seat.name in physical_processes():
        return

    source, reason = proof
    response_data = {"phase": "closed", "episode_closed": True, "applied": False}
    if reason == "wall_budget":
        response_data["error"] = (
            "The simulator reached its original wall-clock deadline. "
            "The requested operation was not applied."
        )
    else:
        response_data["error"] = (
            "The original simulator session has ended. The requested operation was not applied."
        )
    envelope = {"success": False, "contentItems": [
        {"type": "inputText", "text": json.dumps(response_data)}
    ]}
    payload = (json.dumps(envelope) + "\n").encode()
    if not write_once(response, payload):
        return

    evidence = seat / "private" / "relay-closures"
    evidence.mkdir(exist_ok=True)
    record = {"seat": seat.name, "request": request.name, "response": response.name,
              "source": str(source.relative_to(seat)), "reason": reason,
              "sha256": hashlib.sha256(payload).hexdigest(), "recorded_unix": time.time(),
              "operation_applied": False}
    write_once(evidence / response.name, (json.dumps(record) + "\n").encode())


def relay(root, name, filename, raw, wait_seconds=4):
    if not SEAT.fullmatch(name) or not REQUEST.fullmatch(filename):
        raise ValueError("Expected an original OCE O1/O2 seat and a numbered request.")
    seat = root / "channel" / "seats" / name
    request = seat / "inbox" / filename
    response = seat / "outbox" / filename.replace("request-", "response-", 1)
    if raw:
        incoming = json.loads(raw)
        if not write_once(request, raw.encode()) and read_record(request) != incoming:
            raise ValueError("A different request already exists for this seat and number.")

    recover_closed_reply(seat, request, response)
    until = time.monotonic() + wait_seconds
    while not response.is_file() and time.monotonic() < until:
        time.sleep(0.1)
    if not response.is_file():
        recover_closed_reply(seat, request, response)
    if not response.is_file():
        return json.dumps({"waiting": True})
    if response.stat().st_size > 45000:
        return json.dumps({"binary": True})
    return response.read_text()


if __name__ == "__main__":
    print(relay(ROOT, *sys.argv[1:4]), end="")
