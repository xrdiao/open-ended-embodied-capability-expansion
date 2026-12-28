from pathlib import Path

import numpy as np
from scipy.special import expit
from scipy.spatial.transform import Rotation


class WalkingPolicy:
    """Unitree RL Gym's December 2024 G1 actor, evaluated at 50 Hz.

    The arrays are the float32 parameters of deploy/pre_train/g1/motion.pt
    from commit 757b05158058a2a8005810c2bb2e1e8667cf3f17. See LICENSE.Unitree.
    """

    def __init__(self):
        with np.load(Path(__file__).with_name("g1_walk_2024.npz")) as data:
            self.input = data["input"]
            self.recurrent = data["recurrent"]
            self.bias = data["input_bias"] + data["recurrent_bias"]
            self.actor_in = data["actor_in"]
            self.actor_bias = data["actor_bias"]
            self.actor_out = data["actor_out"]
            self.out_bias = data["out_bias"]
        self.default = np.array([-.1, 0, 0, .3, -.2, 0] * 2)
        self.kp = np.array([100, 100, 100, 150, 40, 40] * 2)
        self.kd = np.array([2, 2, 2, 4, 2, 2] * 2)
        self.hidden = np.zeros(64, dtype=np.float32)
        self.cell = np.zeros(64, dtype=np.float32)
        self.action = np.zeros(12, dtype=np.float32)
        self.update_time = -np.inf

    def target(self, state, command, time):
        if time + .00001 >= self.update_time:
            self.update_time = time + .020
            gravity = Rotation.from_quat(state[[5, 6, 7, 4]]).inv().apply([0, 0, -1])
            phase = (2*np.pi/.8) * time
            obs = np.r_[state[40:43] * .25, gravity, command * [2, 2, .25],
                        state[8:20] - self.default, .05 * state[43:55], self.action,
                        np.sin(phase), np.cos(phase)].astype(np.float32)
            gates = self.input @ obs + self.recurrent @ self.hidden + self.bias
            gate_in, forget, candidate, gate_out = np.split(gates, 4)
            self.cell = expit(forget) * self.cell + expit(gate_in) * np.tanh(candidate)
            self.hidden = expit(gate_out) * np.tanh(self.cell)
            actor = self.actor_in @ self.hidden + self.actor_bias
            actor = np.where(actor > 0, actor, np.expm1(actor))
            self.action = self.actor_out @ actor + self.out_bias
        return self.default + .25 * self.action

    def torque(self, state, command, time):
        target = self.target(state, command, time)
        return self.kp * (target - state[8:20]) - self.kd * state[43:55]
