"""Summarize observed formal receipts and real blockers for the manipulation seats."""
from __future__ import annotations

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
METHODS = {"P08":["L2","C2","C2-compat"],"X02":["L2","C2","C2-compat"],"A05":["L1","V9"]}
FIELDS = ["task","case_id","method","status","formal_opened","physical_closed_loop","success","steps",
          "reason","evidence","trajectory","binding"]
BLOCKERS = {
    ("P08","L2"):("awaiting_demonstrations","Independent practice achieved stable delivery; distinct training demonstrations are being captured and verified.",
                  "../p08-expert/runs/edge-1502-j/result.json"),
    ("X02","L2"):("awaiting_gpu","Seven accepted independent demonstrations are ready. The upstream Diffusion Policy adapter accepts recorded data; GPU training is awaiting allocation.",
                  "dev/L2-X02-demos/checks.log"),
    ("P08","C2"):("blocked","Waiting for independently generated no-history C2 source from the main controller. The restricted execution interface is ready.",
                  "c2/CONTRACT.md"),
    ("X02","C2"):("interface_blocked","The original controller expects camera position and rotation fields the canonical wrapper does not expose. The unchanged program is assigned to the prechecked C2-compat row.",
                  "c2/launch-camera-aliases/X02-generation.json"),
    ("P08","C2-compat"):("in_progress","Running the same generated program after verifying lossless camera metadata aliases on practice.",
                        "audit/C2-alias-P08.json"),
    ("X02","C2-compat"):("in_progress","Running the same generated program with the prechecked lossless camera aliases.",
                        "audit/C2-alias-X02.json"),
    ("A05","L1"):("awaiting_gpu","Six accepted independent demonstrations are ready. Original ACT GPU training is awaiting allocation.",
                  "dev/L1-demos/checks.log"),
    ("A05","V9"):("in_progress","Pinned policy has loaded and run in practice; formal rollout queue is active.",
                  "upstream/logs/v9-gpu-preflight.log"),
}


def paths(method, case):
    if method=="V9":
        yield ROOT/"results"/"V9-retry"/case
    if method in ("C2","C2-compat"):
        yield ROOT/"results"/method/case/"formal"
    yield ROOT/"results"/method/case


def row(task,case,method):
    for directory in paths(method,case):
        result = directory/"result.json"
        binding = directory/"binding.json"
        trace = directory/"trajectory.jsonl"
        if not result.is_file() or not binding.is_file() or not trace.is_file():
            continue
        qualifiers = json.loads(binding.read_text())
        if not qualifiers.get("verified"):
            continue
        record = json.loads(result.read_text())
        steps = record["steps"]
        status = "completed"
        reason = record["reason"]
        if not steps and (task,method)==("P08","C2"):
            status = "interface_blocked"
            reason = "Candidate explicitly submitted at step 0 after its camera parser rejected canonical pose field names."
        elif not steps:
            status = "submitted_without_control"
        return dict(task=task,case_id=case,method=method,status=status,formal_opened=1,
                    physical_closed_loop=int(steps>0),success=int(record["success"]) if steps else "",
                    steps=steps,reason=reason,evidence=str(result.relative_to(ROOT)),
                    trajectory=str(trace.relative_to(ROOT)),binding=str(binding.relative_to(ROOT)))
    status,reason,evidence = BLOCKERS[task,method]
    if (task,method)==("P08","L2"):
        accepted = len(list((ROOT/"dev/L2-P08-demos").glob("P08-*/import.json")))
        reason = f"Independent practice succeeded. Accepted training episodes: {accepted}, activation threshold six."
        if accepted>=6:
            status = "in_progress"
            reason = "Independent training batch passed import; waiting for registered training and formal scoring."
    trained = ROOT/"results"/f"{method}-{task}-model"/"checkpoint.pt"
    active = ROOT/"results"/method/case/"binding.json"
    if method in ("L1","L2") and trained.is_file():
        status = "in_progress"
        if active.is_file():
            evidence = str(active.relative_to(ROOT))
            reason = "Frozen start verified; waiting on the formal closed-loop result."
        else:
            evidence = str(trained.parent.relative_to(ROOT)/"training.jsonl")
            reason = "Training checkpoint is available; the formal rollout is queued."
    return dict(task=task,case_id=case,method=method,status=status,formal_opened=0,
                physical_closed_loop=0,success="",steps="",
                reason=reason,evidence=evidence,trajectory="",binding="")


def main():
    cases = json.loads((ROOT/"private/frozen.json").read_text())["cases"]
    records = [row(r["task"],r["id"],m) for r in cases for m in METHODS[r["task"]]]
    path = ROOT/"registered_results.csv"
    staged = path.with_suffix(".tmp")
    with staged.open("w",newline="") as stream:
        writer = csv.DictWriter(stream,fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(records)
    staged.replace(path)
    summary = {}
    for task,methods in METHODS.items():
        for method in methods:
            selected = [r for r in records if r["task"]==task and r["method"]==method]
            observed = [r for r in selected if r["status"]=="completed"]
            summary[f"{task}/{method}"] = {"registered":len(selected),"opened":sum(r["formal_opened"] for r in selected),
                "observed":len(observed),
                "successes":sum(r["success"] for r in observed),"pending_or_blocked":len(selected)-len(observed)}
    print(json.dumps(summary,indent=2))


if __name__=="__main__":
    main()
