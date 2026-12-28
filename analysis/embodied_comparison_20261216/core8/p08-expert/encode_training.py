"""Build L2-format training arrays by strictly replaying an accepted P08 demonstration."""
import argparse
import hashlib
import json
from pathlib import Path
import socket
import time

import mujoco as mj
import numpy as np

from plant import Plant
from scenes import practice_row

IMAGE, STRIDE, CAMERA = 96, 8, "overhead"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check(observed, expected, label):
    if observed != expected:
        raise ValueError(f"recorded/replayed {label} mismatch")


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("source",type=Path)
    ap.add_argument("output",type=Path)
    args=ap.parse_args()
    initial=json.loads((args.source/"initial.json").read_text())
    result=json.loads((args.source/"result.json").read_text())
    seed=initial["row"]["seed"]
    if not (seed>=1500 and initial["task"]=="P08" and result["success"]
            and result["physical_delivery"] and result["stable_steps"]>=20):
        raise ValueError("source must be a successful independent P08 demonstration")
    row=practice_row("P08",seed)
    check(row,initial["row"],"independent row")
    log=args.source/"trajectory.jsonl"
    records=[json.loads(line) for line in log.open()]
    check(len(records),result["steps"]+1,"step count")
    clock, cpu=time.monotonic(),time.process_time()
    sim=Plant(row,args.output,capture=True)
    renderer=mj.Renderer(sim.model,height=IMAGE,width=IMAGE)
    images, ticks, states, actions = [],[],[],[]
    try:
        copied=json.loads((args.output/"initial.json").read_text())
        for key in ("scene_xml_sha256","reset_sha256","prewarm_sha256","first_frame_sha256"):
            check(copied[key],initial[key],key)
        check(sim.data.qpos.tolist(),records[0]["qpos"],"initial state")
        for i,record in enumerate(records[1:]):
            if i%STRIDE==0:
                renderer.update_scene(sim.data,camera=CAMERA)
                images.append(renderer.render().copy())
                ticks.append(i)
            states.append(sim.state()["position"])
            actions.append(record["ctrl"])
            sim.step(record["ctrl"])
            check(sim.tick,record["step"],"step")
            check(sim.data.qpos.tolist(),record["qpos"],f"qpos at {sim.tick}")
            check(sim.stable,record["stable_steps"],f"predicate at {sim.tick}")
        sim.finish("independent_training_demo_replay")
        replay=json.loads((args.output/"result.json").read_text())
        for key in ("success","physical_delivery","stable_steps","last_checks"):
            check(replay[key],result[key],key)
        artifact=args.output/"demo.npz"
        np.savez_compressed(artifact,image=np.asarray(images),frame_ticks=np.asarray(ticks),
                            state=np.asarray(states,dtype=np.float32),action=np.asarray(actions,dtype=np.float32))
        (args.output/"replay-receipt.json").write_text(json.dumps(dict(seed=seed,source=str(args.source),
            trajectory_sha256=digest(log),rgb_shape=list(np.shape(images)),camera=CAMERA,stride=STRIDE,
            controls=len(actions),state_action_size=[8,8],demo_sha256=digest(artifact),
            wall_s=time.monotonic()-clock,process_cpu_s=time.process_time()-cpu,host=socket.gethostname(),
            l2_seed_range=2200<=seed<2300),indent=2)+"\n")
    finally:
        renderer.close()
        sim.close()


if __name__=="__main__":
    main()
