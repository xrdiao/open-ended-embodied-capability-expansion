"""Acquire independent practice snapshots on sysu without touching seats."""
import json, os
from pathlib import Path
import numpy as np
from evaluate import seed_process, save_views
from scene import Scene, WARMUP_STEPS

out=Path("stage/reference")
out.mkdir(parents=True,exist_ok=True)
for suite in ("libero_spatial","libero_object"):
    path=out/suite
    path.mkdir(exist_ok=False)
    index=5
    seed=20261215+index
    seed_process(seed)
    s=Scene(suite,0,index,seed)
    try:
        images=save_views(s,path/"rgb","initial")
        np.savez_compressed(path/"initial-sim-state.npz",fixed=s.fixed_state_vector,warm=s.start_state_vector)
        names=("init_file_state_sha256","fixed_state_sha256","start_state_sha256")
        payload=dict(suite=suite,task=0,init_index=index,seed=seed,language=s.language,
             initial_robot_state=s.state().tolist(),initial_images=images,physical_budget=s.budget,
             state_hashes={name:getattr(s,name) for name in names},success_predicate=s.success,
             control_steps=s.steps,warmup_steps=WARMUP_STEPS,controller="OSC_POSE",
             control_hz=s.env.env.control_freq,physics_dt=float(s.sim.model.opt.timestep),host=os.uname().nodename)
        (path/"initial.json").write_text(json.dumps(payload,indent=2,ensure_ascii=False)+"\n")
        print(json.dumps(payload,ensure_ascii=False),flush=True)
    finally:
        s.close()
