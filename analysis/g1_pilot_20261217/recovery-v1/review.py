import hashlib
from hash_compat import file_sha256
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3] / "oce-g1-pilot-20261217" / "recovery-v1"

def write(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, indent=2) + "\n")
    tmp.replace(path)

def digest(candidate):
    manifest = []
    for item in sorted(candidate.rglob("*")):
        name = item.relative_to(candidate).as_posix()
        mode = item.lstat().st_mode
        if item.is_symlink():
            value = os.readlink(item)
        elif item.is_file():
            with item.open("rb") as stream:
                value = file_sha256(stream)
        else:
            value = None
        manifest.append([name,mode,value])
    return hashlib.sha256(json.dumps(manifest).encode()).hexdigest()

def review(seat, dest):
    candidate = ROOT / ("frozen-" + seat)
    frozen = digest(candidate)
    write(dest / "candidate.json", {"sha256": frozen})
    finishes = {}
    for label, case in (("S", "supine"), ("H", "h1")):
        attempts = finishes[label] = []
        for number in range(1,4):
            name = f"{label}-{number}"
            folder = dest / name
            folder.mkdir()
            assert digest(candidate) == frozen, "frozen candidate changed"
            start = time.time()
            with (folder / "launcher.log").open("x") as log:
                proc = subprocess.Popen([sys.executable, "-B", str(HERE / "host.py"),
                                         "judge", seat, str(folder.relative_to(ROOT / "eval" / seat)), case], stdout=log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    rc = proc.wait(timeout=155)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()
                    rc = 124
            assert digest(candidate) == frozen, "frozen candidate changed"
            result = folder / "result.json"
            complete = rc == 0 and result.is_file()
            if complete:
                json.loads(result.read_text())
            record = dict(attempt=name, start=start, end=time.time(), rc=rc, complete=complete)
            write(folder / "attempt.json", record)
            attempts.append(record)
            if complete:
                break
            if number < 3:
                time.sleep(number * 3)
    write(dest / "terminal.json", dict(slot=seat,candidate_sha256=frozen,starts=finishes))

if __name__ == "__main__":
    seat = sys.argv[1]
    assert seat in {x["id"] for x in json.loads((HERE / "ATTEMPTS.json").read_text())}
    dest = ROOT / "eval" / seat
    if len(sys.argv) == 3 and sys.argv[2] == "--compat-replay":
        dest = dest / "compat-py310"
    dest.mkdir(exist_ok=True)
    try:
        review(seat,dest)
    except Exception as exc:
        write(dest / "failure.json", dict(error=repr(exc)))
        raise
