"""Gather actual training, evaluation and device-wide GPU samples from method receipts."""
import csv
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
LOGS = ROOT/"upstream/logs"


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def seconds(path):
    if path.is_file():
        match=re.search(r"^real\s+(\d+)m([0-9.]+)s",path.read_text(),re.M)
        if match:
            return round(int(match[1])*60+float(match[2]),3)
    return None


def gpu(paths):
    samples=[]
    for path in paths:
        with path.open() as file:
            for row in csv.reader(file):
                if len(row)>2 and row[1].split() and row[1].split()[0].isdigit():
                    samples.append(int(row[1].split()[0]))
    return {"device_peak_sample_mib":max(samples,default=None),"gpu_sample_count":len(samples),
            "sample_logs":[str(path.relative_to(ROOT)) for path in sorted(paths)]}


def summarize():
    summary={}
    for method,task in (("L1","A05"),("L2","X02"),("L2","P08")):
        model=f"{method}-{task}"
        folder=ROOT/"results"/f"{model}-model"
        weight=folder/"checkpoint.pt"
        if not weight.is_file():
            continue
        summary[task+"/"+method]={
            "training_wall_seconds":seconds(LOGS/f"{model}-train.log"),
            "trained_checkpoint_sha256":sha(weight),
            "training_metadata":json.loads((folder/"method.json").read_text()),
            "cases_wall_seconds":{f"{task}-{i}":seconds(LOGS/f"{model}-{task}-{i}.log") for i in range(5)},
            **gpu([LOGS/f"{model}-gpu.csv"]),
        }
    summary["A05/V9"]={
        "checkpoint_revision":"27aff44aa5fdde6442ecfbb38cfa41d6a8edbd4f",
        "loaded_checkpoint_sha256":sha(ROOT/"upstream/v9/model.safetensors"),
        "cases_wall_seconds":{f"A05-{i}":seconds(LOGS/f"v9{'-retry' if i<4 else ''}-A05-{i}.log")
                              for i in range(5)},
        "resource_scope":"Device samples during A05-0..3. A05-4 has only start/end readings.",
        **gpu(list(LOGS.glob("v9-retry-*-gpu.csv"))),
    }
    target=ROOT/"audit/resource-summary.json"
    target.write_text(json.dumps(summary,indent=2)+"\n")
    for method,info in summary.items():
        print(method,info.get("training_wall_seconds"),info["device_peak_sample_mib"],info["cases_wall_seconds"])


if __name__=="__main__":
    summarize()
