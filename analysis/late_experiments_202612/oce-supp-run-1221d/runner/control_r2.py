import fcntl
import json
import os
from pathlib import Path
import subprocess as sp
import sys
import time

ROOT = Path(__file__).resolve().parent
DISPATCH = ROOT / "dispatch"
SEATS = json.loads((ROOT.parent / "SEATS.json").read_text())
PLAN = SEATS["order"]
CONDITION = {seat: entry["condition"] for seat, entry in SEATS["seats"].items()}

def read(path):
    return json.loads(path.read_text()) if path.is_file() else None

def save(path, data):
    temp = path.with_name(f".{path.name}.{os.getpid()}")
    temp.write_text(json.dumps(data, ensure_ascii=False) + "\n")
    temp.replace(path)

def note(seat, event, **details):
    with (DISPATCH / "events.jsonl").open("a") as stream:
        stream.write(json.dumps(dict(at=time.time(), seat=seat, event=event, **details), ensure_ascii=False)+"\n")
        stream.flush()
        os.fsync(stream.fileno())

def alive(pid):
    try:
        return Path(f"/proc/{pid}/stat").read_text().rsplit(")",1)[1].split()[0] != "Z"
    except FileNotFoundError:
        return False

def inspect(seat, channel):
    start = read(DISPATCH / f"{seat}.start.json")
    terminal = read(channel / "terminal.json")
    session = None
    turns = []
    native = channel / "native.jsonl"
    if native.exists():
        for line in native.read_text().splitlines():
            try:
                event = json.loads(line)
            except json.JSONDecodeError:
                continue
            if event.get("type") == "thread":
                session = event
            if event.get("type") == "turn_start":
                turns.append(event)
    pending = []
    for path in sorted(channel.glob("request-*.json")):
        index = path.stem.split("-",1)[1]
        if not (channel / f"response-{index}.json").exists():
            pending.append(dict(index=index, args=read(path)))
    return dict(start=start, session=session, turns=turns, terminal=terminal, pending=pending,
                live=bool(start and alive(start["pid"])))

def main():
    action, seat = sys.argv[1:3]
    assert seat in PLAN
    channel = ROOT / "channels" / seat
    start_path = DISPATCH / f"{seat}.start.json"
    if action == "inspect":
        return inspect(seat,channel)
    with (DISPATCH / "controller.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if action == "start":
            if not start_path.exists():
                for predecessor in PLAN[:PLAN.index(seat)]:
                    assert (DISPATCH / f"{predecessor}.start.json").is_file() or (DISPATCH / f"{predecessor}.closed.json").is_file() or (DISPATCH / f"{predecessor}.retry.json").is_file(), predecessor
                open_seats = [other for other in PLAN if
                              (DISPATCH / f"{other}.start.json").is_file() and
                              not (DISPATCH / f"{other}.closed.json").is_file()]
                assert len(open_seats) < 2, open_seats
                assert not channel.exists()
                from guard import granted
                assert granted(ROOT.parent,seat), "No current verified model response"
                group = CONDITION[seat]
                workspace = ROOT.parent/"seats"/seat
                assert SEATS['seats'][seat]['enabled']
                sp.run([str(ROOT.parent/'.venv/bin/python'),'-B','local_device.py'],cwd=ROOT.parent,input=json.dumps({'seat':seat}),text=True,check=True,timeout=90)
                note(seat,"launch_intent",group=group)
                with (DISPATCH / f"{seat}.launch.log").open("x") as stream:
                    proc = sp.Popen([sys.executable,"-B",str(ROOT/"native.py"),str(workspace),
                                      str(channel),group],stdin=sp.DEVNULL,stdout=stream,
                                     stderr=sp.STDOUT,start_new_session=True)
                record = dict(pid=proc.pid, launched=time.time(), group=group, workspace=str(workspace))
                save(start_path,record)
                note(seat,"native_process_started",**record)
            return inspect(seat,channel)
        if action == "deliver":
            index = sys.argv[3]
            assert len(index)==4 and index.isdigit()
            assert (channel / f"request-{index}.json").is_file()
            data = json.load(sys.stdin)
            response = channel / f"response-{index}.json"
            if not response.exists():
                evidence = channel / f"receipt-{index}.json"
                save(evidence,data["audit"])
                save(response,data["public"])
                note(seat,"device_response_delivered",index=index,request=data["public"].get("request"))
            return dict(delivered=index)
        if action == "stop":
            assert start_path.exists()
            stop = channel / "stop"
            why = sys.argv[3]
            if not stop.is_file():
                stop.write_text(why+"\n")
                note(seat,"native_stop_requested",reason=why)
            return inspect(seat,channel)
        if action == "close":
            status=inspect(seat,channel)
            assert not status["live"]
            closed = DISPATCH / f"{seat}.closed.json"
            if not closed.exists():
                data=json.load(sys.stdin)
                save(closed,data)
                note(seat,"seat_closed",classification=data["classification"])
            return read(closed)
    raise ValueError(action)

if __name__ == "__main__":
    os.umask(0o077)
    print(json.dumps(main(),ensure_ascii=False))
