"""Cross-check completed methods, case bindings and logged control-step denominators."""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    with path.open("rb") as data:
        return hashlib.file_digest(data,"sha256").hexdigest()


def verify():
    registry = list(csv.DictReader((ROOT/"registered_results.csv").open()))
    groups = {}
    for row in registry:
        task, method, case = row["task"],row["method"],row["case_id"]
        label = f"{task}/{method}"
        group = groups.setdefault(label,{"registered":0,"opened":0,"observed":0,"successes":0,"results":[]})
        group["registered"] += 1
        if row["formal_opened"]=="0":
            assert not row["success"] and not row["steps"]
            continue
        group["opened"]+=1
        report = ROOT/row["evidence"]
        receipt = ROOT/row["binding"]
        trace = ROOT/row["trajectory"]
        result = json.loads(report.read_text())
        verified = json.loads(receipt.read_text())
        assert verified["verified"] and verified["case_id"]==case
        assert verified["manifest_sha256"]==digest(ROOT/"private/frozen.json")
        assert verified["reference_initial_sha256"]==digest(ROOT/"freeze"/case/"initial.json")
        closed_loop = row["physical_closed_loop"]=="1"
        assert closed_loop==bool(result["steps"])
        if closed_loop:
            assert int(row["success"])==int(result["success"])
        else:
            assert not row["success"] and not result["success"]
        valid=0
        initial=None
        changed=False
        max_stable=0
        last_stable=0
        with trace.open() as log:
            for i,line in enumerate(log):
                step=json.loads(line)
                assert step["step"]==i
                if i==0:
                    initial=step["ctrl"]
                else:
                    changed |= step["ctrl"]!=initial
                last_stable=step["stable_steps"]
                max_stable=max(max_stable,last_stable)
                valid+=1
        assert valid==int(row["steps"])+1==result["steps"]+1
        assert last_stable==result["stable_steps"]
        completed = {"case":case,"steps":result["steps"],"success":result["success"],
                     "actuators_changed":changed,"registered_status":row["status"],
                     "max_stable_delivery_steps":max_stable,"stable_steps_at_finish":last_stable,
                     "physical_delivery_at_finish":result["physical_delivery"],"handoff_events":result["handoff_events"],
                     "trace_sha256":digest(trace),"result_sha256":digest(report)}
        group["observed"]+=int(closed_loop)
        if closed_loop:
            group["successes"]+=int(result["success"])
        group["results"].append(completed)
    print(json.dumps(groups,indent=2,ensure_ascii=False))


if __name__=="__main__":
    verify()
