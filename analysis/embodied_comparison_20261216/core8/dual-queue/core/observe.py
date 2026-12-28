#!/usr/bin/env python3
"""Publish sysu resource and terminal evidence for the independent OCE queue."""
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import time

CORE = Path(__file__).resolve().parents[2]
OUT = CORE / "dual-queue" / "core"
MANIFEST_SHA = "5284f30ebbb573245fea9356b70cabea34ca0b4014337aef0b6fd8766e247276"
GIB = 1 << 30
ID = re.compile(r"[a-z][0-9]+-[0-4]-(?:o1|o2|c1)\Z")

def emit(path, data):
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2) + "\n")
    temporary.replace(path)

def cpu_ticks():
    fields = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
    return sum(fields), fields[3] + fields[4]

def cpu_percent(previous, current):
    total = current[0] - previous[0]
    return round((1 - (current[1] - previous[1]) / total) * 100, 1) if total else None

def memory_bytes():
    return next(int(line.split()[1]) * 1024 for line in Path("/proc/meminfo").read_text().splitlines()
                if line.startswith("MemAvailable:"))

def ledger():
    with (CORE / "ledger.csv").open(newline="") as source:
        return {
            "-".join((row["task"].lower(), row["case_id"].split("-")[-1], row["method"].lower())): row["status"]
            for row in csv.DictReader(source) if row["method"] in ("O1", "O2", "C1")
        }

def read_json(path):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return None

def seat_events(current):
    live = []
    terminal = []
    for path in sorted((CORE / "channel" / "launch").glob("*.json")):
        seat = path.stem
        if not ID.fullmatch(seat):
            continue
        private = CORE / "channel" / "seats" / seat / "private"
        native_path = private / "terminal.json"
        native = read_json(native_path)
        if native is None:
            live.append(seat)
            continue
        formal = next((p for p in (private / "result.json", private / "plant/formal/result.json") if p.is_file()), None)
        broker = read_json(private / "broker-status.json") or {}
        entry = {"seat": seat, "ledger_status": current.get(seat), "native_status": native.get("status"),
                 "native_terminal": str(native_path.relative_to(CORE)),
                 "native_sha256": hashlib.sha256(native_path.read_bytes()).hexdigest(),
                 "broker_reason": broker.get("reason"),
                 "formal_result": str(formal.relative_to(CORE)) if formal else None}
        history = OUT / "terminal-events" / (seat + "-" + entry["native_sha256"] + ".json")
        if not history.exists():
            emit(history, {**entry, "observed_at": time.time()})
        terminal.append(entry)
    return live, terminal

def main():
    data = (CORE / "DUAL_QUEUE_CANDIDATES.json").read_bytes()
    if hashlib.sha256(data).hexdigest() != MANIFEST_SHA:
        raise RuntimeError("candidate manifest differs from frozen digest")
    candidates = json.loads(data)["sysu_candidates"]
    (OUT / "terminal-events").mkdir(parents=True, exist_ok=True)
    with (OUT / "observer.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous = cpu_ticks()
        while True:
            current = ledger()
            live, terminal = seat_events(current)
            memory = memory_bytes()
            sample = cpu_ticks()
            cpu = cpu_percent(previous, sample)
            previous = sample
            load = os.getloadavg()[0]
            cores = len(os.sched_getaffinity(0))
            claims = {path.stem for path in (OUT / "claims").glob("*.json")}
            blocked = {path.stem for path in (OUT / "blocked").glob("*.json")}
            seen = set(live) | {item["seat"] for item in terminal} | claims | blocked
            seat_dir = CORE / "channel" / "seats"
            if cpu is not None and cpu < 72 and load < cores * 0.8:
                eligible = [c["id"] for c in candidates if c["method"] == "C1" and
                            c["id"] not in seen and not (seat_dir / c["id"]).exists() and
                            current.get(c["id"]) == "pending" and
                            (c["id"] != "h07-0-c1" or any(t["seat"] == "h07-0-o1" for t in terminal)) and
                            memory >= (4 + (max(2.5, c["peak_gib"]) if c["task"] in ("P01","P02") else c["peak_gib"])) * GIB]
            else:
                eligible = []
            emit(OUT / "observer-status.json", {"pid": os.getpid(), "sampled_at": time.time(), "mem_available_bytes": memory,
                 "reserved_bytes": 4 * GIB, "cpu_percent": cpu, "load1": load, "cores": cores,
                 "active_launches": live, "terminal_count": len(terminal), "eligible_c1": eligible,
                 "cross_host_execution": "authorized native RD session required"})
            time.sleep(8)

if __name__ == "__main__":
    main()
