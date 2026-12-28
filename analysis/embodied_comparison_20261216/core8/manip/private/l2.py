"""Train and run the upstream DiffusionUnetImagePolicy on independent task demonstrations."""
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

from expert import Controller, x02
from plant import Plant, write_json
from scenes import practice_row
from serve import frozen_row, verify_frozen

ROOT = Path(__file__).resolve().parent.parent
IMAGE = 96
HORIZON = 16
ACTION_STEPS = 8
STRIDE = 8
CAMERA = "overhead"
SEED = 20261216
COMMIT = "5ba07ac6661db573af695b419a7947ecb704690f"


def order_vector(sim):
    order = sim.handle({"op":"document"})["sample_to_slot"] if sim.task=="X02" else {}
    result = np.zeros((4,3),dtype=np.float32)
    for label,slot in order.items():
        result[int(label)-1,"ABC".index(slot)]=1
    return result.flatten() if sim.task=="X02" else np.empty(0,dtype=np.float32)


class Demonstrator(Controller):
    def __init__(self, plant):
        super().__init__(plant)
        self.images, self.frame_ticks, self.states, self.actions = [],[],[],[]
        # Lower-cost rasterization of independent demonstrations only.
        self.model.vis.quality.shadowsize = 512
        self.renderer = mj.Renderer(self.model,height=IMAGE,width=IMAGE)
        self.order = order_vector(plant)

    def transition(self, goal, duration):
        previous = self.ctrl.copy()
        low,high = self.model.actuator_ctrlrange.T
        for i in range(1,duration+1):
            t = i/duration
            action = np.clip(previous+(3*t*t-2*t*t*t)*(goal-previous),low,high)
            if len(self.actions)%STRIDE==0:
                self.renderer.update_scene(self.sim.data,camera=CAMERA)
                self.images.append(self.renderer.render().copy())
                self.frame_ticks.append(len(self.actions))
            self.states.append(np.r_[self.sim.state()["position"],self.order])
            self.actions.append(action)
            self.sim.step(action)
        self.ctrl = goal.copy()


def collect(args):
    if not 2200<=args.seed<2300:
        raise ValueError("L2 demonstration seed must be independent, in 2200..2299")
    row = practice_row(args.task,args.seed)
    plant = Plant(row,args.out,capture=False)
    control = Demonstrator(plant)
    try:
        if args.task=="X02":
            x02(control,row,approach=.010)
        else:
            raise RuntimeError("No successful P08 demonstration strategy is registered")
    except RuntimeError as exc:
        print(str(exc))
        plant.finish("demonstration_interrupted")
    finally:
        control.renderer.close()
        plant.close()
    result = json.loads((args.out/"result.json").read_text())
    if result["success"]:
        actions = np.asarray(control.actions,dtype=np.float32)
        if args.task=="X02":
            missing = np.array([str(i) in plant.meta["missing"] for i in range(1,5)],dtype=np.float32)
            actions = np.hstack([actions,np.broadcast_to(missing,(len(actions),4))])
        np.savez_compressed(args.out/"demo.npz",image=np.asarray(control.images),
                            frame_ticks=np.asarray(control.frame_ticks),state=np.asarray(control.states,dtype=np.float32),
                            action=actions)


def policy(task, device):
    import torch
    import torchvision
    from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
    sys.path.insert(0,str(ROOT/"upstream/diffusion_policy"))
    from diffusion_policy.model.vision.multi_image_obs_encoder import MultiImageObsEncoder
    from diffusion_policy.policy.diffusion_unet_image_policy import DiffusionUnetImagePolicy
    state_dim,action_dim = (20,12) if task=="X02" else (8,8)
    spec = {"obs": {"rgb": {"shape": [3,IMAGE,IMAGE], "type": "rgb"},
                    "state": {"shape": [state_dim], "type":"low_dim"}},
            "action":{"shape":[action_dim]}}
    resnet = torchvision.models.resnet18(weights=None)
    resnet.fc = torch.nn.Identity()
    encoder = MultiImageObsEncoder(spec, rgb_model=resnet, use_group_norm=True)
    scheduler = DDPMScheduler(num_train_timesteps=100, beta_schedule="squaredcos_cap_v2",
                              clip_sample=True,prediction_type="epsilon")
    return DiffusionUnetImagePolicy(spec,scheduler,encoder,HORIZON,ACTION_STEPS,2,
                                    num_inference_steps=100,diffusion_step_embed_dim=128,
                                    down_dims=(128,256,512)).to(device)


def training(args):
    import torch
    sys.path.insert(0,str(ROOT/"upstream/diffusion_policy"))
    from diffusion_policy.model.common.normalizer import LinearNormalizer
    from diffusion_policy.common.normalize_util import get_image_range_normalizer
    rng = np.random.default_rng(SEED)
    torch.manual_seed(SEED)
    torch.set_num_threads(1)
    files = sorted(args.demos.glob("*/demo.npz"))
    if len(files)<6:
        raise RuntimeError(f"need six accepted {args.task} experts; observed {len(files)}")
    examples = []
    for path in files:
        initial = json.loads((path.parent/"initial.json").read_text())
        assert initial["task"]==args.task and 2200<=initial["row"]["seed"]<2300
        assert json.loads((path.parent/"result.json").read_text())["success"]
        with np.load(path) as source:
            examples.append({k:source[k] for k in source.files})
    args.out.mkdir(parents=True,exist_ok=False)
    net = policy(args.task,"cuda")
    normalizer = LinearNormalizer()
    normalizer.fit({k:np.concatenate([ep[k] for ep in examples]) for k in ("state","action")},
                   last_n_dims=1,mode="limits")
    normalizer["rgb"] = get_image_range_normalizer()
    net.set_normalizer(normalizer)
    net.to("cuda")
    net.train()
    optim = torch.optim.AdamW(net.parameters(),lr=1e-4,betas=(.95,.999),weight_decay=1e-6)
    write_json(args.out/"method.json",{
        "method":"L2","task":args.task,"commit":COMMIT,"seed":SEED,"updates":args.updates,
        "batch":args.batch_size,"camera":CAMERA,"image_size":IMAGE,"horizon":HORIZON,
        "n_action_steps":ACTION_STEPS,"denoiser_steps":100,"demo_rgb_stride":STRIDE,
        "demo_shadow_map":512,"demonstrations":[str(path) for path in files],
        "x02_report":"Four task report channels learned with actuator actions; latest chunk mean threshold 0.5.",
    })
    with (args.out/"training.jsonl").open("x",buffering=1) as log:
        for it in range(1,args.updates+1):
            rgb,state,actions = [],[],[]
            for ep_i in rng.integers(len(examples),size=args.batch_size):
                ep = examples[ep_i]
                k = rng.integers(len(ep["frame_ticks"]))
                t = int(ep["frame_ticks"][k])
                frames = ep["image"][[max(k-1,0),k]]
                rgb.append(frames)
                state.append(ep["state"][[max(t-1,0),t]])
                actions.append(ep["action"][np.clip(np.arange(t-1,t-1+HORIZON),0,len(ep["action"])-1)])
            imgs = torch.as_tensor(np.asarray(rgb),device="cuda").permute(0,1,4,2,3).float()/255.
            state_tensor = torch.as_tensor(np.asarray(state),device="cuda")
            action_tensor = torch.as_tensor(np.asarray(actions),device="cuda")
            optim.zero_grad(set_to_none=True)
            loss = net.compute_loss({"obs":{"rgb":imgs,"state":state_tensor},"action":action_tensor})
            loss.backward()
            optim.step()
            log.write(json.dumps({"update":it,"loss":float(loss.detach())})+"\n")
            if it%100==0 or it==args.updates:
                path = args.out/"checkpoint.pending"
                torch.save({"updates":it,"state_dict":net.state_dict()},path)
                path.replace(args.out/"checkpoint.pt")


def evaluate(args):
    import torch
    torch.manual_seed(SEED)
    torch.set_num_threads(1)
    row = frozen_row(args.case)
    net = policy(row["task"],"cuda")
    checkpoint = torch.load(args.model/"checkpoint.pt",map_location="cpu",weights_only=True)
    net.load_state_dict(checkpoint["state_dict"])
    net.to("cuda")
    net.eval()
    sim = Plant(row,args.out)
    try:
        verify_frozen(sim,row)
        with (args.model/"checkpoint.pt").open("rb") as file:
            digest=hashlib.file_digest(file,"sha256").hexdigest()
        write_json(sim.output/"method.json",{"method":"L2","commit":COMMIT,"weight_sha256":digest,
                                             "checkpoint_updates":checkpoint["updates"]})
        low,high = sim.model.actuator_ctrlrange.T
        payload = order_vector(sim)
        frames,states = [],[]
        with torch.inference_mode():
            while sim.tick<sim.spec["steps"]:
                rgb = Image.open(BytesIO(sim.capture(CAMERA))).resize((IMAGE,IMAGE),Image.Resampling.BILINEAR)
                frames.append(np.asarray(rgb))
                states.append(np.r_[sim.state()["position"],payload])
                if len(frames)>2:
                    frames.pop(0)
                    states.pop(0)
                rgb_tensor = torch.as_tensor(np.asarray(frames[-2:] if len(frames)==2 else frames*2),
                                             device="cuda").permute(0,3,1,2)[None].float()/255
                state_tensor = torch.as_tensor(np.asarray(states[-2:] if len(states)==2 else states*2,dtype=np.float32),
                                               device="cuda")[None]
                chunk = net.predict_action({"rgb":rgb_tensor,"state":state_tensor})["action"][0].cpu().numpy()
                for vector in chunk[:sim.spec["steps"]-sim.tick]:
                    sim.step(np.clip(vector[:sim.model.nu],low,high))
        missing = [str(i+1) for i,probability in enumerate(chunk[:,sim.model.nu:].mean(axis=0)) if probability>=.5]
        sim.finish("l2_control_budget",missing if sim.task=="X02" else None)
    finally:
        sim.close()


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    commands=cli.add_subparsers(dest="command",required=True)
    c=commands.add_parser("collect")
    c.add_argument("--seed",type=int,required=True)
    t=commands.add_parser("train")
    t.add_argument("--demos",type=Path,required=True)
    t.add_argument("--updates",type=int,default=1000)
    t.add_argument("--batch-size",type=int,default=8)
    e=commands.add_parser("evaluate")
    e.add_argument("--case",required=True)
    e.add_argument("--model",type=Path,required=True)
    for cmd in (c,t):
        cmd.add_argument("--task",choices=["P08","X02"],required=True)
    for cmd in (c,t,e):
        cmd.add_argument("--out",type=Path,required=True)
    args=cli.parse_args()
    {"collect":collect,"train":training,"evaluate":evaluate}[args.command](args)
