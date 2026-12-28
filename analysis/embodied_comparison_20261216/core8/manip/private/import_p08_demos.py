"""Validate and import completed P08 demonstration episodes under the research scope."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import mujoco as mj
import numpy as np

from scenes import JOINTS, compile_case

ROOT = Path(__file__).resolve().parent.parent
AUTHORIZED = ROOT.parent/"p08-expert"
DESTINATION = ROOT/"dev/L2-P08-demos"


def digest(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file,"sha256").hexdigest()


def verify(source, directory):
    initial = json.loads((source/"initial.json").read_text())
    row = initial["row"]
    seed = row["seed"]
    if initial["task"]!="P08" or not 2200<=seed<2300:
        raise ValueError(f"independent P08 training seed required: {source}")
    result_path = source/"result.json"
    result = json.loads(result_path.read_text())
    if not (result["success"] and result["physical_delivery"] and result["stable_steps"]>=20):
        raise ValueError(f"demonstration has no verified complete delivery: {source}")
    model_path = source/"model.xml"
    expected = directory/"compiled.xml"
    compile_case(row,expected)
    if digest(model_path) != digest(expected) or digest(model_path)!=initial["scene_xml_sha256"]:
        raise ValueError(f"demonstration was captured on a different physical scene: {source}")
    model = mj.MjModel.from_xml_path(str(model_path))
    q_indices = [int(model.joint(name).qposadr[0]) for name in JOINTS["P08"]]
    trace_path = source/"trajectory.jsonl"
    traces = []
    with trace_path.open() as file:
        for k,line in enumerate(file):
            rec = json.loads(line)
            if rec["step"]!=k:
                raise ValueError(f"nonconsecutive control trace at {k}: {source}")
            traces.append(rec)
    steps = result["steps"]
    if len(traces)!=steps+1:
        raise ValueError(f"trace count does not agree with result: {source}")
    demo_file = source/"demo.npz"
    with np.load(demo_file,allow_pickle=False) as demo:
        frames, ticks = demo["image"], demo["frame_ticks"]
        state, action = demo["state"],demo["action"]
        if frames.dtype!=np.uint8 or frames.shape!=(len(ticks),96,96,3):
            raise ValueError(f"invalid observation dimensions: {source}")
        if (ticks.ndim!=1 or len(ticks)<2 or ticks.dtype.kind not in "iu" or
                ticks[0]<0 or ticks[-1]>=steps or np.any(np.diff(ticks)<=0)):
            raise ValueError(f"invalid observation time indices: {source}")
        if state.shape!=(steps,8) or action.shape!=(steps,8):
            raise ValueError(f"invalid proprioception or action dimensions: {source}")
        observed_state = np.asarray([record["qpos"] for record in traces[:-1]])[:,q_indices]
        observed_ctrl = np.asarray([record["ctrl"] for record in traces[1:]])
        if not np.allclose(state,observed_state,rtol=1e-6,atol=1e-6):
            raise ValueError(f"proprioception does not match corresponding pre-control trace: {source}")
        if not np.allclose(action,observed_ctrl,rtol=1e-6,atol=1e-6):
            raise ValueError(f"actions do not match the physical controls: {source}")
        return seed, {"source":str(source),"seed":seed,"successful":True,
                      "steps":steps,"stable_steps":result["stable_steps"],"rgb_samples":len(frames),
                      "source_sha256":{f.name:digest(f) for f in
                          (result_path,source/"initial.json",model_path,trace_path,demo_file)}}


def ingest(source):
    source=source.resolve(strict=True)
    if not source.is_dir() or not source.is_relative_to(AUTHORIZED.resolve()):
        raise ValueError("source must be in the assigned independent P08 research directory")
    with TemporaryDirectory(prefix=".verify-",dir=DESTINATION) as staging:
        scratch=Path(staging)
        seed, report=verify(source,scratch)
        target=DESTINATION/f"P08-{seed}"
        if target.exists():
            before=json.loads((target/"import.json").read_text())
            if before!=report:
                raise ValueError(f"immutable demonstration already imported with other provenance: {target}")
        else:
            temporary=scratch/"episode"
            temporary.mkdir()
            for name in ("initial.json","result.json","demo.npz"):
                shutil.copyfile(source/name,temporary/name)
            (temporary/"import.json").write_text(json.dumps(report,indent=2)+"\n")
            temporary.rename(target)
    return report


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("source",type=Path,nargs="+")
    args=parser.parse_args()
    DESTINATION.mkdir(parents=True,exist_ok=True)
    print(json.dumps([ingest(source) for source in args.source],indent=2))
