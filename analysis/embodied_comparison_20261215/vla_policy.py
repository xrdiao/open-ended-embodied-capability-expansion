"""LeRobot SmolVLA policy and serialized processors on the shared RGB/state."""
import gc
import time

import numpy as np
import torch

from scene import ROOT


class SmolVLA:
    def __init__(self, device):
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        self.device = torch.device(device)
        checkpoint = ROOT / "weights/smolvla_libero"
        vlm = ROOT / "weights/smolvlm2"
        config = PreTrainedConfig.from_pretrained(checkpoint, local_files_only=True)
        config.device = "cpu"
        config.vlm_model_name = str(vlm)
        self.policy = SmolVLAPolicy.from_pretrained(
            checkpoint, config=config, local_files_only=True, strict=True
        )
        # Pascal lacks native BF16. Preserve the checkpoint's values in FP32.
        self.policy.float().to(self.device).eval()
        self.policy.config.device = str(self.device)
        self.pre, self.post = make_pre_post_processors(
            policy_cfg=config,
            pretrained_path=str(checkpoint),
            preprocessor_overrides={
                "device_processor": {"device": str(self.device)},
                "tokenizer_processor": {"tokenizer_name": str(vlm)},
            },
        )
        gc.collect()
        print(f"Checkpoint verified by strict load on {device}.", flush=True)

    def reset(self):
        self.policy.reset()
        if self.device.type == "cuda":
            torch.cuda.reset_peak_memory_stats(self.device)

    @torch.inference_mode()
    def take(self, scene, turn, deadline):
        front, wrist = scene.images().values()
        observation = {
            "observation.images.image": torch.from_numpy(front).permute(2, 0, 1).float() / 255,
            "observation.images.image2": torch.from_numpy(wrist).permute(2, 0, 1).float() / 255,
            "observation.state": torch.from_numpy(scene.state()),
            "task": scene.language,
        }
        processed = self.pre(observation)
        control = []
        for _ in range(min(self.policy.config.n_action_steps, scene.budget - scene.steps)):
            if time.monotonic() >= deadline:
                break
            predicted = self.policy.select_action(processed)
            action = np.asarray(self.post(predicted).float().cpu().numpy()).reshape(-1)
            if action.shape != (7,) or not np.isfinite(action).all():
                raise RuntimeError(f"Bad action from checkpoint: {action}")
            control.append(action.tolist())
        peak = (torch.cuda.max_memory_allocated(self.device) if self.device.type == "cuda" else None)
        return None, control, {"device": str(self.device), "cuda_peak_allocated_bytes": peak,
                               "parameters_dtype": str(next(self.policy.parameters()).dtype)}
