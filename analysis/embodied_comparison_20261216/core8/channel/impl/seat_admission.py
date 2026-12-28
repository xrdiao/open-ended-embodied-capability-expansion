#!/usr/bin/env python3
"""Serialize admission for the core8 O1/O2 trials on sysu."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

LIMIT = 4
ROOT = Path(__file__).resolve().parents[2]
STATE = ROOT / "channel" / "oce-admission"
SEAT = re.compile(r"(?:p0[128]|x02|a05|t03|q03|h07)-[0-4]-o[12]")
PHYSICAL_CMD = re.compile(r"(?:panda_seat(?:_v2)?|manip_seat|loco_seat)\.py(?: |$)")
PHYSICAL_SEAT = re.compile(r"(?:^|[ /])channel/seats/(" + SEAT.pattern + r")(?: |$)")


def publish(path, obj):
    stage = path.with_name("." + path.name + ".pending")
    stage.write_text(json.dumps(obj, sort_keys=True) + "\n")
    stage.replace(path)


def process_start(pid):
    try:
        return (Path("/proc") / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()[19]
    except (FileNotFoundError, ProcessLookupError, PermissionError, IndexError):
        return None


def physical_processes():
    processes = {}
    output = subprocess.check_output(["ps", "-eo", "pid=,args="], text=True)
    for entry in output.splitlines():
        vals = entry.split(None, 1)
        if len(vals) != 2:
            continue
        pid, command = vals
        if not PHYSICAL_CMD.search(command):
            continue
        seat = PHYSICAL_SEAT.search(command)
        if seat is None:
            continue
        if str(ROOT) not in command:
            try:
                cwd = (Path("/proc") / pid / "cwd").resolve(strict=True)
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
            if not cwd.is_relative_to(ROOT):
                continue
        processes[seat[1]] = int(pid)
    return processes


def active_seats(native, physical):
    active = {seat: {"native": True} for seat in native}
    for seat, pid in physical.items():
        active.setdefault(seat, {})["physical_pid"] = pid
    for path in STATE.glob("*.claim.json"):
        entry = json.loads(path.read_text())
        seat = entry["seat"]
        owner = process_start(entry["pid"])
        private = ROOT / "channel" / "seats" / seat / "private"
        archived = (private / "terminal.json").is_file()
        starting = owner is not None and owner == entry["process_start"]
        pending_native = not archived and (private.is_dir() or seat in native)
        if starting or pending_native:
            active.setdefault(seat, {})["claim_pid"] = entry["pid"]
    return active


def main():
    args = argparse.ArgumentParser(description=__doc__)
    modes = args.add_mutually_exclusive_group(required=True)
    modes.add_argument("--inventory", action="store_true")
    modes.add_argument("--enter")
    modes.add_argument("--allowed")
    args.add_argument("--native", help="JSON array of active or starting lihe-native OCE seats.")
    args.add_argument("--resume-existing", action="store_true")
    options = args.parse_args()
    seat = options.enter or options.allowed
    if seat and not SEAT.fullmatch(seat):
        args.error("The admission gate accepts O1/O2 seats only.")

    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    with (STATE / "admission.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        snapshot = STATE / "native-state.json"
        if options.native is not None:
            native = json.loads(options.native)
            if not isinstance(native, list) or not all(isinstance(s, str) and SEAT.fullmatch(s) for s in native):
                args.error("Only active O1/O2 seat identifiers are accepted in a native snapshot.")
            publish(snapshot, {"seats": sorted(set(native)), "time": time.time()})
        elif not snapshot.is_file():
            print("OCE admission requires a native-host recovery snapshot.", file=sys.stderr)
            return 75

        native = set(json.loads(snapshot.read_text())["seats"])
        physical = physical_processes()
        active = active_seats(native, physical)
        if options.inventory:
            print(json.dumps({"limit": LIMIT, "active": active,
                              "available": max(0, LIMIT - len(active)), "observed_unix": time.time()}))
            return 0

        readiness_path = ROOT / "channel" / "recovery-e37a" / "admission-readiness.json"
        if readiness_path.is_file() and not options.resume_existing:
            readiness = json.loads(readiness_path.read_text())
            ready_tasks = readiness.get("eligible_for_new_formal", [])
            if (readiness.get("cross_turn_new_request_approval_verified") is not True
                    or seat.split("-")[0] not in ready_tasks):
                print("OCE admission held pending verified RD relay continuity for this route.",
                      file=sys.stderr)
                return 75

        if options.resume_existing:
            if seat not in active or seat in physical:
                print("The original seat must exist without a second physical broker.", file=sys.stderr)
                return 75
        elif len(active) >= LIMIT or seat in active:
            print(f"OCE admission deferred: {len(active)} active/starting O1+O2 seats, hard limit {LIMIT}.",
                  file=sys.stderr)
            return 75

        if options.enter:
            pid = os.getppid()
            publish(STATE / (seat + ".claim.json"),
                    {"seat": seat, "pid": pid, "process_start": process_start(pid), "time": time.time()})
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
