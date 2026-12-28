"""Apply one episode to one Unix socket. Keep scenario/evidence outside the public mount."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import socket
import time

import numpy as np
from PIL import Image

from plant import Plant, sha, write_json
from scenes import INTERFACE, practice_row

PRIVATE = Path(__file__).resolve().parent


def frozen_row(case_id):
    manifest = json.loads((PRIVATE/"frozen.json").read_text())
    return next(row for row in manifest["cases"] if row["id"]==case_id)



def verify_frozen(plant, row):
    reference = PRIVATE.parent / "freeze" / row["id"] / "initial.json"
    keys = ["reset_sha256","prewarm_sha256","scene_xml_sha256"]
    before = json.loads(reference.read_text())
    observed = json.loads((plant.output/"initial.json").read_text())
    failures = [key for key in keys if before[key]!=observed[key]]
    encoded_match = before["first_frame_sha256"]==observed["first_frame_sha256"]
    if not encoded_match:
        for camera in before["first_frame_sha256"]:
            name = f"first-{camera}.png"
            with Image.open(reference.parent/name) as expected, Image.open(plant.output/name) as got:
                if not np.array_equal(np.asarray(expected),np.asarray(got)):
                    failures.append(f"first_frame:{camera}")
    write_json(plant.output/"binding.json",{
        "case_id":row["id"],"manifest_sha256":sha(PRIVATE/"frozen.json"),
        "reference_initial_sha256":sha(reference),"verified":not failures,"mismatch":failures,
        "encoded_frame_sha_matches":encoded_match,"first_frame_rgb_verified":not any(
            key.startswith("first_frame:") for key in failures),
    })
    if failures:
        raise ValueError("formal initialization does not match the frozen scene")


def serve(plant, path, max_wall):
    os.umask(0o077)
    deadline = time.monotonic()+max_wall
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as server:
        server.bind(str(path))
        server.listen(4)
        try:
            while not plant.finished and time.monotonic()<deadline:
                server.settimeout(min(.5, max(.001,deadline-time.monotonic())))
                try:
                    connection,_ = server.accept()
                except TimeoutError:
                    continue
                with connection:
                    connection.settimeout(min(5,max(.001,deadline-time.monotonic())))
                    with connection.makefile("rwb") as link:
                        try:
                            raw = link.readline(65537)
                            if not raw:
                                continue
                            if len(raw)>65536:
                                raise ValueError("request too large")
                            req = json.loads(raw)
                            if not isinstance(req,dict):
                                raise ValueError("request must be a JSON object")
                            response = {"ok":True,"data":plant.handle(req)}
                        except (ValueError, TypeError, TimeoutError) as exc:
                            response = {"ok":False,"error":str(exc)}
                        try:
                            link.write(json.dumps(response,separators=(",",":"),allow_nan=False).encode()+b"\n")
                            link.flush()
                        except OSError:
                            # A dropped response never repeats a control action.
                            pass
            if not plant.finished:
                plant.finish("wall_time_limit")
        finally:
            path.unlink(missing_ok=True)


def main():
    cli = argparse.ArgumentParser()
    cases = cli.add_mutually_exclusive_group(required=True)
    cases.add_argument("--case")
    cases.add_argument("--practice", choices=INTERFACE)
    cli.add_argument("--practice-seed", type=int, default=900)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--socket", type=Path)
    cli.add_argument("--wall-seconds", type=int)
    cli.add_argument("--snapshot", action="store_true")
    args = cli.parse_args()
    if not args.snapshot and (not args.socket or not args.wall_seconds or args.wall_seconds<=0):
        cli.error("episode requires a socket and positive wall budget")
    if args.practice and not 900<=args.practice_seed<10000:
        cli.error("practice seeds must be in [900,10000)")
    row = practice_row(args.practice,args.practice_seed) if args.practice else frozen_row(args.case)
    plant = Plant(row,args.out)
    try:
        if args.case and not args.snapshot:
            verify_frozen(plant,row)
        if not args.snapshot:
            serve(plant,args.socket,args.wall_seconds)
    finally:
        plant.close()


if __name__=="__main__":
    main()
