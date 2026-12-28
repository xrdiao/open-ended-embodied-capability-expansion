#!/usr/bin/env python3
"""Recover only a verified terminal reply for an original OCE O1/O2 request."""
import argparse
import hashlib
import json
import time

from oce_relay_mailbox import REQUEST, closure_source, recover_closed_reply, write_once
from seat_admission import ROOT, SEAT, physical_processes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seat")
    parser.add_argument("request")
    parser.add_argument("--observed-waiting-native", action="store_true",
                        help="An RD read confirmed this exact request still waiting on lihe.")
    args = parser.parse_args()
    if not SEAT.fullmatch(args.seat) or not REQUEST.fullmatch(args.request):
        parser.error("Expected an original O1/O2 seat and numbered request.")
    seat = ROOT / "channel" / "seats" / args.seat
    original = seat / "inbox" / args.request
    response = seat / "outbox" / args.request.replace("request-", "response-", 1)
    if response.exists():
        print(response.read_text(), end="")
        return 0
    source = closure_source(seat / "private")
    if not source or args.seat in physical_processes():
        parser.error("No authoritative closure without a live physical broker.")
    if original.exists():
        recover_closed_reply(seat, original, response)
    elif args.observed_waiting_native:
        proof, reason = source
        if reason != "wall_budget":
            parser.error("A never-delivered call needs the original wall-budget closure proof.")
        body = {"phase": "closed", "episode_closed": True, "applied": False,
                "error": "The original simulator reached its wall-clock limit before this request arrived. This request was not applied."}
        result = {"success": False, "contentItems": [
            {"type": "inputText", "text": json.dumps(body)}
        ]}
        data = (json.dumps(result) + "\n").encode()
        if write_once(response, data):
            ledger = seat / "private" / "relay-closures"
            ledger.mkdir(exist_ok=True)
            receipt = {"seat": args.seat, "request": original.name, "response": response.name,
                       "source": str(proof.relative_to(seat)),
                       "source_sha256": hashlib.sha256(proof.read_bytes()).hexdigest(),
                       "sha256": hashlib.sha256(data).hexdigest(), "reason": reason,
                       "recorded_unix": time.time(), "request_seen_native_only": True,
                       "operation_applied": False}
            write_once(ledger / response.name, (json.dumps(receipt) + "\n").encode())
    if not response.is_file():
        parser.error("No existing response and no verified native waiting request.")
    print(response.read_text(), end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
