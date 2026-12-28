"""WTY Go2 CTS deployment adapter for the public effort bridge."""
import numpy as np

from policy import HIGH, LEG_MAJOR, LOW, NOMINAL

WTY_SHA256 = "3e102d0d5e69aebd25e071bcdd87637596561111f924b160ed5ceb0d5c70f400"
TO_IO = np.argsort(LEG_MAJOR)


class WtyPolicy:
    kp = 23.
    kd = .30

    def __init__(self, path):
        import torch
        self.torch = torch
        torch.set_num_threads(1)
        self.policy = torch.jit.load(str(path), map_location="cpu").eval()
        self.previous = np.zeros(12)
        self.last_target = NOMINAL.copy()
        self.infer(np.zeros(45, dtype=np.float32))

    def infer(self, observation):
        with self.torch.inference_mode():
            result = self.policy(self.torch.from_numpy(observation[None]))
            if isinstance(result, tuple):
                result = result[0]
            action = result.cpu().numpy().reshape(-1)
        if action.shape != (12,) or not np.isfinite(action).all():
            raise ValueError("Invalid WTY Go2 policy result")
        return action

    def target(self, state, command):
        observation = np.r_[.25*state["omega"], -state["rot"][2],
                            command*np.array([2.,2.,.25]),
                            (state["q"]-NOMINAL)[LEG_MAJOR],
                            .05*state["dq"][LEG_MAJOR], self.previous].astype(np.float32)
        action = self.infer(observation)
        proposal = np.clip(NOMINAL+.25*action[TO_IO], LOW, HIGH)
        self.last_target += np.clip(proposal-self.last_target, -.24, .24)
        self.previous = ((self.last_target-NOMINAL)/.25)[LEG_MAJOR]
        return self.last_target.copy()
