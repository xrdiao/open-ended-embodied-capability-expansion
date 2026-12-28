#!/usr/bin/env python3
"""Independently enumerate recorded OCE transport interruptions without scoring them."""
import csv
import hashlib
import json
from pathlib import Path
from tempfile import NamedTemporaryFile


ROOT = Path(__file__).resolve().parent
COLUMNS = ("task", "case_id", "method", "seat", "request", "status", "event",
           "formal_entered", "recorded_unix", "window", "artifact", "sha256")


def formal_start(folder):
    path = folder / "trajectory.jsonl"
    if not path.is_file():
        path = folder / "broker.jsonl"
    if path.is_file():
        with path.open() as source:
            for line in source:
                if not line.endswith("\n"):
                    break
                event = json.loads(line)
                if event.get("stage") == "formal" and isinstance(event.get("time"), (float, int)):
                    return event["time"]
    return None


def main():
    with (ROOT / "oce_seats.csv").open(newline="") as source:
        seats = list(csv.DictReader(source))
    if len(seats) != 80 or {seat["method"] for seat in seats} != {"O1", "O2"}:
        raise ValueError("Expected the exact original OCE roster.")
    rows = []
    formal_exposed = set()
    for seat in seats:
        folder = ROOT / "channel/seats" / seat["seat"] / "private"
        paths = sorted(folder.glob("relay-refusal-*.json"))
        start = formal_start(folder) if paths else None
        for path in paths:
            payload = path.read_bytes()
            refusal = json.loads(payload)
            if (refusal["seat"] != seat["seat"] or refusal["request_not_sent"] is not True
                    or refusal["action_applied"] is not False):
                raise ValueError(f"Invalid relay refusal record: {path}")
            request = refusal["request"]
            if (folder.parent / "inbox" / request).exists():
                raise ValueError(f"Refusal record contradicts the original inbox: {path}")
            timestamp = path.stat().st_mtime
            if start is not None and start <= timestamp:
                window = "after_formal_start"
                formal_exposed.add(seat["seat"])
            elif start is not None or seat["formal_entered"] == "0":
                window = "before_formal_start"
            else:
                window = "unknown"
                formal_exposed.add(seat["seat"])
            rows.append(seat | {"request": request, "event": refusal["reason"],
                        "recorded_unix": timestamp, "window": window,
                        "artifact": str(path.relative_to(ROOT)),
                        "sha256": hashlib.sha256(payload).hexdigest()})
    with NamedTemporaryFile("w", dir=ROOT / "audit", newline="", delete=False) as staged:
        writer = csv.DictWriter(staged, fieldnames=COLUMNS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    Path(staged.name).replace(ROOT / "audit" / "oce_transport_events.csv")
    with (ROOT / "oce_pairs.csv").open(newline="") as source:
        pairs = [row for row in csv.DictReader(source) if row["paired_valid"] == "1"]
    excluded = {(row["task"], row["case_id"]) for row in rows if row["seat"] in formal_exposed}
    unaffected = [row for row in pairs if (row["task"], row["case_id"]) not in excluded]
    print(json.dumps({"refused_packets": len(rows),
                      "affected_seats": sorted({row["seat"] for row in rows}),
                      "formally_exposed_or_unknown_seats": sorted(formal_exposed),
                      "paired_without_recorded_formal_refusal": len(unaffected),
                      "o1_delivered_in_unaffected_pairs": sum(int(row["o1_success"]) for row in unaffected),
                      "o2_delivered_in_unaffected_pairs": sum(int(row["o2_success"]) for row in unaffected)}))


if __name__ == "__main__":
    main()
