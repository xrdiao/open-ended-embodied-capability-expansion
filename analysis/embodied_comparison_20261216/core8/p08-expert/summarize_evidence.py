"""Summarize only independent evidence under the P08 expert directory."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import math
import re


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarize(directory):
    initial=json.loads((directory/"initial.json").read_text())
    seed=initial["row"]["seed"]
    assert seed>=1500 and initial["task"]=="P08" and not initial["initial_delivery"]
    hashes={p.name:sha(p) for p in sorted(directory.iterdir()) if p.is_file()}
    assert hashes["model.xml"]==initial["scene_xml_sha256"]
    assert hashes["reset.npz"]==initial["reset_sha256"]
    assert hashes["prewarmed.npz"]==initial["prewarm_sha256"]
    assert len(initial["first_frame_sha256"])==3
    for camera,value in initial["first_frame_sha256"].items():
        assert hashes[f"first-{camera}.png"]==value
    with (directory/"trajectory.jsonl").open() as f:
        states=[json.loads(line) for line in f]
    assert [x["step"] for x in states]==list(range(len(states)))
    assert all(len(x["ctrl"])==8 and all(math.isfinite(v) for v in x["ctrl"]) for x in states)
    result=json.loads((directory/"result.json").read_text()) if "result.json" in hashes else None
    if result:
        assert result["steps"]==len(states)-1
        assert result["stable_steps"]==states[-1]["stable_steps"]
        assert result["success"]==(result["physical_delivery"] and result["stable_steps"]>=20)
    timing={}; stages=[]
    log=directory.with_suffix(".log")
    if log.exists():
        hashes[log.name]=sha(log)
        for line in log.read_text().splitlines():
            timed=re.fullmatch("(real|user|sys) ([0-9.]+)",line)
            if timed:
                timing[timed[1]]=float(timed[2])
            if line.startswith("{"):
                state=json.loads(line)
                checks=state.get("physical")
                if checks is not None:
                    stages.append(dict(tag=state["stage"],step=state["step"],tcp=state["tcp"],
                        panel_centers=state["panel_centers"],minimum_panel_z=min(x[2] for x in state["panel_centers"]),
                        physical={k:v for k,v in checks.items() if k!="contact_forces"},
                        left_contact=sum(x[2] for x in state["receipt_contacts"] if x[1]=="left_finger"),
                        right_contact=sum(x[2] for x in state["receipt_contacts"] if x[1]=="right_finger")))
                if state.get("stage")=="end_of_stroke":
                    stages.append(dict(tag="end_of_stroke",step=state["step"],distal_tip=state["distal_tip"]))
    cost=json.loads((directory/"cost.json").read_text()) if "cost.json" in hashes else {}
    if result is None and directory.name=="curl-1501-a":
        timing.update(rd_command_timeout_s=55,rd_operation="30d4cf97-4621-48f2-8723-becf243c4178")
    exit_path=directory.with_suffix(".exit")
    if exit_path.exists():
        timing["shell_exit_code"]=int(exit_path.read_text())
    return dict(path=str(directory),seed=seed,initial=initial["row"],control_steps=len(states)-1,
                physical_samples=sum(x["physical"] for x in states),
                first_stable_step=next((x["step"] for x in states if x["stable_steps"]>=20),None),
                result=result, timing=timing, cost={k:v for k,v in cost.items() if k!="result"},
                stages=stages,sha256=hashes)


def main():
    runs=[summarize(d) for d in sorted(Path("runs").iterdir()) if d.is_dir() and (d/"initial.json").is_file()]
    l2=[summarize(d) for d in sorted(Path("l2-ready").glob("*"))
        if d.is_dir() and (d/"replay-receipt.json").exists()]
    counts=Counter("success" if (d["result"] or {}).get("success") else
                   "failed_delivery" if d["result"] and d["control_steps"] else
                   "zero_control_screen" if d["result"] else "interrupted"
                   for d in runs)
    print(json.dumps(dict(runs=runs,l2_replay=l2,counts=dict(counts),
        physical_steps=sum(x["control_steps"] for x in runs),
        measured_wall_s=sum(x["timing"].get("real",0) for x in runs),
        measured_cpu_s=sum(x["timing"].get("user",0)+x["timing"].get("sys",0) for x in runs)),
        indent=2,ensure_ascii=False))


if __name__=="__main__":
    main()
