"""Apply the pinned public Transfer Cube checkpoint unchanged on the A05 interface."""
from __future__ import annotations

import argparse
import hashlib
from io import BytesIO
from pathlib import Path

import numpy as np
from PIL import Image
import torch
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors

from plant import Plant, write_json
from scenes import practice_row
from serve import frozen_row, verify_frozen

ROOT = Path(__file__).resolve().parent.parent
WEIGHTS = ROOT/"upstream/v9"
REVISION = "27aff44aa5fdde6442ecfbb38cfa41d6a8edbd4f"
WEIGHT_HASH = "6fe4fbeb8d5f9c5bf4a865c2d2385f67364816b197683757e580bc66a52aa7a2"
GRIPPER = [6,13]
ALA_CLOSED, ALA_OPEN = .002,.037


def run(args):
    with (WEIGHTS/"model.safetensors").open("rb") as stream:
        actual = hashlib.file_digest(stream,"sha256").hexdigest()
    if actual!=WEIGHT_HASH:
        raise RuntimeError("checkpoint digest mismatch")
    torch.set_num_threads(1)
    config = PreTrainedConfig.from_pretrained(WEIGHTS,local_files_only=True)
    config.device = args.device
    # The frozen checkpoint includes the entire backbone.
    config.pretrained_backbone_weights = None
    policy = ACTPolicy.from_pretrained(WEIGHTS,config=config,local_files_only=True,strict=True)
    preprocess, postprocess = make_pre_post_processors(
        config, pretrained_path=str(WEIGHTS),
        preprocessor_overrides={"device_processor":{"device":args.device}})
    model_receipt = {
        "method":"V9","revision":REVISION,"weights_sha256":actual,
        "device":str(next(policy.parameters()).device),"torch":torch.__version__,
        "parameter_count":sum(p.numel() for p in policy.parameters()),
        "adaptation":"overhead_cam RGB bilinearly resized to 640×480; native joint order; "
                     "ALOHA 2 finger actuator range mapped to original normalized [0,1]; "
                     "preserve arm identities; sample 50 Hz original chunks on the 20 Hz "
                     "arena grid, 100 originals per each 40 arena steps.",
    }
    if args.load_only:
        write_json(args.out,model_receipt)
        return
    row = frozen_row(args.case) if args.case else practice_row("A05",args.practice)
    if row["task"]!="A05":
        raise ValueError("V9 is registered only on A05")
    plant = Plant(row,args.out)
    try:
        if args.case:
            verify_frozen(plant,row)
        limits = np.asarray(plant.describe()["ctrl_range"])
        write_json(plant.output/"method.json",model_receipt)
        chunk = None
        clip_count = 0
        with torch.inference_mode():
            for step in range(args.probe_steps or plant.spec["steps"]):
                if step%40==0:
                    RGB = Image.open(BytesIO(plant.capture("overhead_cam")))
                    RGB = RGB.resize((640,480), Image.Resampling.BILINEAR)
                    frame = torch.from_numpy(np.array(RGB)).permute(2,0,1).float()/255
                    state = np.asarray(plant.state()["position"],dtype=np.float32)
                    state[GRIPPER] = (state[GRIPPER]-ALA_CLOSED)/(ALA_OPEN-ALA_CLOSED)
                    batch = preprocess({"observation.images.top":frame,
                                        "observation.state":torch.from_numpy(state)})
                    chunk = policy.predict_action_chunk(batch)
                idx = ((step%40)*5)//2
                q = postprocess(chunk[:,idx]).detach().cpu().numpy()[0].astype(float)
                q[GRIPPER] = ALA_CLOSED+q[GRIPPER]*(ALA_OPEN-ALA_CLOSED)
                clip_count += int(np.count_nonzero((q<limits[:,0])|(q>limits[:,1])))
                plant.step(np.clip(q,limits[:,0],limits[:,1]))
        plant.finish("v9_practice_probe" if args.practice else "v9_control_budget")
        write_json(plant.output/"adapter-observed.json",{"actuator_limits_clipped":clip_count})
    finally:
        plant.close()


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--case")
    mode.add_argument("--practice",type=int)
    mode.add_argument("--load-only",action="store_true")
    parser.add_argument("--probe-steps",type=int)
    parser.add_argument("--device",choices=["cpu","cuda"],required=True)
    parser.add_argument("--out",type=Path,required=True)
    args = parser.parse_args()
    if args.probe_steps and not args.practice:
        parser.error("--probe-steps is only for practice")
    run(args)
