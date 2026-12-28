"""ALOHA 2 adapter for the original ACT implementation at commit 742c753."""
from __future__ import annotations

import argparse
import hashlib
from io import BytesIO
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np
from PIL import Image

from expert import Controller, a05
from plant import Plant, write_json
from scenes import practice_row
from serve import frozen_row, verify_frozen

ROOT = Path(__file__).resolve().parent.parent
CAMERA = "overhead_cam"
HEIGHT, WIDTH = 120, 160
CHUNK = 100
CHOSEN_SEED = 810051


def obs_rgb(renderer, plant):
    renderer.update_scene(plant.data,camera=CAMERA)
    return renderer.render().copy()


class Recorder(Controller):
    def __init__(self, plant):
        super().__init__(plant)
        self.frames, self.frame_ticks, self.states, self.actions = [], [], [], []
        self.model.vis.quality.shadowsize = 512
        self.renderer = mj.Renderer(self.model,height=HEIGHT,width=WIDTH)

    def transition(self, goal, duration):
        previous = self.ctrl.copy()
        limits = self.model.actuator_ctrlrange
        for i in range(1,duration+1):
            t = i/duration
            action = np.clip(previous+(3*t*t-2*t*t*t)*(goal-previous),limits[:,0],limits[:,1])
            if len(self.actions)%18==0:
                self.frames.append(obs_rgb(self.renderer,self.sim))
                self.frame_ticks.append(len(self.actions))
            self.states.append(self.sim.state()["position"])
            self.actions.append(action)
            self.sim.step(action)
        self.ctrl = goal.copy()


def collect(args):
    if not 1200 <= args.seed < 1300:
        raise ValueError("demonstration seed must be in the reserved independent 1200..1299 range")
    row = practice_row("A05",args.seed)
    plant = Plant(row,args.out,capture=False)
    ctrl = Recorder(plant)
    try:
        a05(ctrl,row)
    except RuntimeError as exc:
        plant.finish("demonstration_interrupted")
        print(str(exc))
    finally:
        ctrl.renderer.close()
        plant.close()
    report = json.loads((args.out/"result.json").read_text())
    if report["success"] and report["full_handoff_observed"]:
        np.savez_compressed(args.out/"demo.npz", image=np.asarray(ctrl.frames,dtype=np.uint8),
                            state=np.asarray(ctrl.states,dtype=np.float32), frame_ticks=np.asarray(ctrl.frame_ticks,dtype=np.int32),
                            actions=np.asarray(ctrl.actions,dtype=np.float32))


def build_policy(output):
    act = ROOT/"upstream/act"
    sys.path[:0] = [str(act),str(act/"detr")]
    from policy import ACTPolicy
    argv = sys.argv[:]
    sys.argv[:] = [argv[0],"--ckpt_dir",str(output),"--policy_class","ACT","--task_name","A05",
                   "--seed",str(CHOSEN_SEED),"--num_epochs","1"]
    try:
        return ACTPolicy({"lr":1e-5,"lr_backbone":1e-5,"backbone":"resnet18",
                          "camera_names":[CAMERA],"num_queries":CHUNK,"kl_weight":10,
                          "enc_layers":4,"dec_layers":7,"nheads":8,"hidden_dim":512,
                          "dim_feedforward":3200})
    finally:
        sys.argv[:] = argv


def train(args):
    import torch
    torch.set_num_threads(1)
    torch.manual_seed(CHOSEN_SEED)
    rng = np.random.default_rng(CHOSEN_SEED)
    demos = sorted(args.demos.glob("*/demo.npz"))
    if len(demos)<6:
        raise RuntimeError(f"need six independently successful A05 demonstrations; found {len(demos)}")
    args.out.mkdir(parents=True,exist_ok=False)
    arrays = []
    for path in demos:
        with np.load(path) as episode:
            arrays.append({k:episode[k] for k in episode.files})
    all_state = np.concatenate([e["state"] for e in arrays])
    all_ctrl = np.concatenate([e["actions"] for e in arrays])
    stats = {"smean":all_state.mean(0),"sstd":all_state.std(0).clip(.01),
             "amean":all_ctrl.mean(0),"astd":all_ctrl.std(0).clip(.01)}
    np.savez(args.out/"dataset_stats.npz",**stats)
    write_json(args.out/"method.json",{
        "method":"L1","act_commit":"742c753c0d4a5d87076c8f69e5628c79a8cc5488",
        "seed":CHOSEN_SEED,"steps":args.updates,"batch_size":args.batch_size,
        "chunk":CHUNK,"image_shape":[HEIGHT,WIDTH,3],"camera":CAMERA,
        "control_hz":20,"demonstration_rgb_stride":18,"demonstration_shadow_map":512,
        "formal_camera_preprocess":"frozen public overhead RGB resized bilinearly to 160×120",
        "demo_steps":[len(x["state"]) for x in arrays],
        "demo_files":[str(path) for path in demos],
    })
    model = build_policy(args.out).cuda()
    model.train()
    optimizer = model.configure_optimizers()
    with (args.out/"training.jsonl").open("x",buffering=1) as losses:
        for update in range(1,args.updates+1):
            qs, ims, act, pads = [],[],[],[]
            for j in rng.integers(len(arrays),size=args.batch_size):
                ep = arrays[j]
                sampling_index = rng.integers(len(ep["frame_ticks"]))
                t = ep["frame_ticks"][sampling_index]
                seq = (ep["actions"][t:t+CHUNK]-stats["amean"])/stats["astd"]
                qs.append((ep["state"][t]-stats["smean"])/stats["sstd"])
                ims.append(ep["image"][sampling_index])
                act.append(np.pad(seq,((0,CHUNK-len(seq)),(0,0))))
                pads.append(np.arange(CHUNK)>=len(seq))
            q = torch.as_tensor(np.asarray(qs),device="cuda")
            im = torch.as_tensor(np.asarray(ims),device="cuda").permute(0,3,1,2)[:,None].float()/255
            a = torch.as_tensor(np.asarray(act),device="cuda")
            padding = torch.as_tensor(np.asarray(pads),device="cuda")
            optimizer.zero_grad(set_to_none=True)
            metrics = model(q,im,a,padding)
            metrics["loss"].backward()
            optimizer.step()
            values = {name:float(value.detach()) for name,value in metrics.items()}
            losses.write(json.dumps({"update":update,**values})+"\n")
            if update%100==0 or update==args.updates:
                pending = args.out/"checkpoint.pending"
                torch.save({"updates":update,"state_dict":model.state_dict()},pending)
                pending.replace(args.out/"checkpoint.pt")


def eval_case(args):
    import torch
    torch.set_num_threads(1)
    model = build_policy(args.model).cuda()
    checkpoint = torch.load(args.model/"checkpoint.pt",map_location="cpu",weights_only=True)
    model.load_state_dict(checkpoint["state_dict"],strict=True)
    model.eval()
    with np.load(args.model/"dataset_stats.npz") as file:
        stats = {k:file[k] for k in file.files}
    row = frozen_row(args.case)
    plant = Plant(row,args.out)
    try:
        verify_frozen(plant,row)
        low,high = plant.model.actuator_ctrlrange.T
        with (args.model/"checkpoint.pt").open("rb") as f:
            digest = hashlib.file_digest(f,"sha256").hexdigest()
        write_json(plant.output/"method.json",{"method":"L1","checkpoint_sha256":digest,
                   "checkpoint_updates":checkpoint["updates"],"camera":CAMERA,"control_hz":20})
        with torch.inference_mode():
            for step in range(plant.spec["steps"]):
                if step%CHUNK==0:
                    q = (np.asarray(plant.state()["position"],dtype=np.float32)-stats["smean"])/stats["sstd"]
                    rgb = Image.open(BytesIO(plant.capture(CAMERA))).resize((WIDTH,HEIGHT),Image.Resampling.BILINEAR)
                    frame = torch.as_tensor(np.array(rgb),device="cuda").permute(2,0,1)[None,None].float()/255
                    chunk = model(torch.as_tensor(q[None],device="cuda"),frame)[0].cpu().numpy()
                action = chunk[step%CHUNK]*stats["astd"]+stats["amean"]
                plant.step(np.clip(action,low,high))
        plant.finish("l1_control_budget")
    finally:
        plant.close()


if __name__=="__main__":
    ap = argparse.ArgumentParser()
    cmds = ap.add_subparsers(dest="command",required=True)
    collection = cmds.add_parser("collect")
    collection.add_argument("--seed",type=int,required=True)
    training = cmds.add_parser("train")
    training.add_argument("--demos",type=Path,required=True)
    training.add_argument("--updates",type=int,default=1000)
    training.add_argument("--batch-size",type=int,default=8)
    evaluation = cmds.add_parser("evaluate")
    evaluation.add_argument("--case",required=True)
    evaluation.add_argument("--model",type=Path,required=True)
    for cmd in (collection,training,evaluation):
        cmd.add_argument("--out",type=Path,required=True)
    args = ap.parse_args()
    {"collect":collect,"train":train,"evaluate":eval_case}[args.command](args)
