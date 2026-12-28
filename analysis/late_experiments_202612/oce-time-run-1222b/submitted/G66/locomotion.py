"""Adapter for the public NVIDIA GR00T decoupled G1 policies."""
from pathlib import Path

import numpy as np
import onnxruntime as ort


class Locomotion:
    """50 Hz policy observations and 500 Hz joint torque feedback."""

    def __init__(self):
        directory = Path(__file__).resolve().parent / "locomotion"
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.sessions = [
            ort.InferenceSession(str(directory / (name + ".onnx")), options,
                                 providers=["CPUExecutionProvider"])
            for name in ("Balance", "Walk")
        ]
        self.inputs = [session.get_inputs()[0].name for session in self.sessions]
        self.kp = np.array([150, 150, 150, 200, 40, 40] * 2 + [250, 250, 250])
        self.kd = np.array([2, 2, 2, 4, 2, 2] * 2 + [5, 5, 5])
        self.nominal = np.array([-.1, 0, 0, .3, -.2, 0] * 2 + [0] * 17)
        self.history = np.zeros((6, 86), dtype=np.float32)
        self.previous = np.zeros(15)
        self.target = self.nominal[:15].copy()
        self.next_sample = 0.

    def torque(self, state, rotation, command, height=.74):
        time = state[0]
        if time + 1.e-8 >= self.next_sample:
            self.next_sample = time + .02
            self.history[:-1] = self.history[1:]
            frame = self.history[-1]
            frame[:3] = command * np.array([2, 2, .5])
            frame[3] = height
            frame[4:7] = 0.
            frame[7:10] = state[40:43] * .5
            frame[10:13] = -rotation[2]
            frame[13:42] = state[8:37] - self.nominal
            frame[42:71] = state[43:72] * .05
            frame[71:86] = self.previous
            mode = int(np.linalg.norm(command) >= .05)
            self.previous = self.sessions[mode].run(
                None, {self.inputs[mode]: self.history.reshape(1, -1)})[0].reshape(15)
            self.target = self.nominal[:15] + .25 * self.previous
        return self.kp * (self.target - state[8:23]) - self.kd * state[43:58]
