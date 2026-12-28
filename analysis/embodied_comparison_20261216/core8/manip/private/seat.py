"""Supervisor for one cold-start seat. Private files are never mounted to the caller."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import socket
import time

from plant import Plant, write_json
from scenes import INTERFACE, CONTROL_HZ, practice_row
from serve import frozen_row, verify_frozen

PRACTICE_RUNS = 12
DEVELOPMENT_SECONDS = 3300
FORMAL_SECONDS = 1800


class Seat:
    def __init__(self, case_id, output):
        self.row = frozen_row(case_id)
        self.output = output
        self.output.mkdir(parents=True,exist_ok=False)
        self.practice_index = 0
        self.deadline = time.monotonic()+DEVELOPMENT_SECONDS
        self.plant = None
        self.formal = False
        self.done = False

    def end_practice(self, reason):
        if self.plant is not None:
            self.plant.finish(reason)
            self.plant.close()
            self.plant = None

    def prepare_formal(self):
        self.end_practice("practice_closed")
        self.formal = True
        self.deadline = time.monotonic()+FORMAL_SECONDS
        self.plant = Plant(self.row,self.output/"formal")
        try:
            verify_frozen(self.plant,self.row)
        except (OSError,ValueError):
            self.done = True
            raise
        return self.plant.describe()

    def handle(self, request):
        op = request.get("op")
        if op=="practice_reset":
            if self.formal or self.practice_index>=PRACTICE_RUNS:
                raise ValueError("practice is unavailable")
            self.end_practice("practice_reset")
            self.practice_index += 1
            row = practice_row(self.row["task"],909+self.practice_index)
            self.plant = Plant(row,self.output/f"practice-{self.practice_index:02d}")
            return self.plant.describe()
        if op=="start":
            if self.formal:
                raise ValueError("formal episode already started")
            return self.prepare_formal()
        if self.plant is None:
            if op=="describe":
                task = INTERFACE[self.row["task"]]
                return {"robot":task["robot"],"goal":task["goal"],"cameras":task["cameras"],
                        "hz":CONTROL_HZ,"control_step_budget":task["steps"],"practice_runs":PRACTICE_RUNS}
            raise ValueError("start a practice scene or the formal episode")
        if op=="step" and "controls" in request:
            controls = request["controls"]
            if not isinstance(controls,list) or not controls or len(controls)>self.plant.state()["controls_left"]:
                raise ValueError("batch must fit the remaining control budget")
            result = None
            for values in controls:
                if time.monotonic()>=self.deadline:
                    break
                result = self.plant.step(values)
        else:
            result = self.plant.handle(request)
        if self.formal and self.plant.finished:
            self.done = True
        return result

    def close(self):
        if self.plant is not None:
            if not self.done:
                self.plant.finish("wall_time_limit")
            self.plant.close()
        write_json(self.output/"seat-status.json",{
            "formal_started":self.formal,"terminal_submission":self.done,
            "practice_started":self.practice_index,
        })


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case",required=True)
    ap.add_argument("--out",required=True,type=Path)
    ap.add_argument("--socket",required=True,type=Path)
    args = ap.parse_args()
    os.umask(0o077)
    seat = Seat(args.case,args.out)
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as server:
        server.bind(str(args.socket))
        server.listen(4)
        try:
            while not seat.done and time.monotonic()<seat.deadline:
                server.settimeout(max(.001,min(.5,seat.deadline-time.monotonic())))
                try:
                    link,_ = server.accept()
                except TimeoutError:
                    continue
                with link:
                    link.settimeout(max(.001,min(8,seat.deadline-time.monotonic())))
                    with link.makefile("rwb") as stream:
                        try:
                            raw = stream.readline(1_000_001)
                            if not raw:
                                continue
                            request = json.loads(raw)
                            if len(raw)>1_000_000 or not isinstance(request,dict):
                                raise ValueError("invalid JSON request")
                            result = seat.handle(request)
                            reply = {"ok":True,"data":result}
                        except (ValueError,TypeError,TimeoutError) as exc:
                            reply = {"ok":False,"error":str(exc)}
                        try:
                            stream.write(json.dumps(reply,allow_nan=False).encode()+b"\n")
                            stream.flush()
                        except OSError:
                            pass
        finally:
            seat.close()
            args.socket.unlink(missing_ok=True)


if __name__=="__main__":
    main()
