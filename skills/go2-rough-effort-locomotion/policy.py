"""Isaac Lab Unitree Go2 rough velocity policy and software effort adapter."""
from pathlib import Path
import sys

import numpy as np

try:
    import onnxruntime as ort
except ModuleNotFoundError as exc:
    if exc.name != "onnxruntime":
        raise
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "anymal-stair-gauge-inspection/scripts"))
    import numpy_onnx as ort

LEGS = ("FL", "FR", "RL", "RR")
AXES = ("hip", "thigh", "calf")
NAMES = [f"{leg}_{joint}" for leg in LEGS for joint in AXES]
LEG_MAJOR = np.arange(12).reshape(3, 4).T.ravel()
NOMINAL = np.array([.1, -.1, .1, -.1, .8, .8, 1., 1., -1.5, -1.5, -1.5, -1.5])
LOW = np.array([-1.02]*4 + [-1.53, -1.53, -.50, -.50] + [-2.69]*4)
HIGH = np.array([1.02]*4 + [3.45, 3.45, 4.50, 4.50] + [-.86]*4)
# Isaac Lab v2.3.1 uses torch.meshgrid(..., indexing="xy") before flattening.
RAYS = np.stack(np.meshgrid(np.linspace(-.8, .8, 17), np.linspace(-.5, .5, 11),
                            indexing="xy"), axis=-1).reshape(-1, 2)


class Go2RoughPolicy:
    def __init__(self, graph_path):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(graph_path), sess_options=options,
                                            providers=["CPUExecutionProvider"])
        self.input = self.session.get_inputs()[0]
        self.output = self.session.get_outputs()[0]
        if self.input.shape != [1, 235] or self.output.shape != [1, 12]:
            raise ValueError("Expected the 235-to-12 Go2 rough checkpoint")
        self.previous = np.zeros(12)

    def target(self, state, command, height):
        rotation = state["rot"]
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        world_xy = state["pos"][:2] + RAYS @ np.array([[c, s], [-s, c]])
        scan = np.clip(state["pos"][2] - height(world_xy) - .5, -1., 1.)
        features = np.concatenate((state["v"], state["omega"], -rotation[2], command,
                                   state["q"] - NOMINAL, state["dq"], self.previous, scan))
        action = self.session.run([self.output.name],
                                  {self.input.name: features[None].astype(np.float32)})[0][0]
        if not np.all(np.isfinite(action)):
            raise FloatingPointError("Non-finite Go2 action")
        self.previous = action.copy()
        return np.clip(NOMINAL + .25 * action, LOW, HIGH)


def leg_major_effort(target, state, kp=38., kd=.55, limit=23.5):
    torque = kp * (target - state["q"]) - kd * state["dq"]
    if not np.all(np.isfinite(torque)):
        raise FloatingPointError("Non-finite Go2 effort")
    return NAMES, np.clip(torque, -limit, limit)[LEG_MAJOR]
