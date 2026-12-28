"""DUET G1 lower-body ONNX policy, revision 439c21bd2817feedd519475e8301195b95cb6fcb.

Source: https://github.com/bae-air-lab/DUET
The checkpoint is exported/arm_robust_v8_21000/policy.onnx.
"""
from pathlib import Path

import numpy as np
import onnxruntime as ort
from scipy.spatial.transform import Rotation


JOINT_IDS = np.r_[np.arange(13), 15:20, 22:27]


class Walking:
    def __init__(self):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        model = Path(__file__).with_name("duet_walk.onnx")
        self.net = ort.InferenceSession(str(model),
                                        sess_options=options, providers=["CPUExecutionProvider"])
        metadata = self.net.get_modelmeta().custom_metadata_map

        def array(key):
            return np.fromstring(metadata[key], sep=",")

        self.offset = array("default_joint_pos")
        self.scale = array("action_scale")
        self.kp = array("joint_stiffness")[:13]
        self.kd = array("joint_damping")[:13]
        self.period = float(metadata["step_dt"])
        self.action = np.zeros(13)
        self.desired = self.offset[:13].copy()
        self.phase = 0.
        self.next = None

    def step(self, s, command):
        t = s[0]
        q, dq = s[8:37], s[43:72]
        if self.next is None or t + .00001 >= self.next:
            self.next = t + self.period if self.next is None else self.next + self.period
            orientation = Rotation.from_quat(s[72:76], scalar_first=True)
            gravity = orientation.inv().apply([0., 0., -1.])
            self.phase = (self.phase + 2. * np.pi * self.period / .6) % (2. * np.pi)
            phase = [np.sin(self.phase), np.cos(self.phase)] if np.linalg.norm(command) >= .10 else [0., 0.]
            offset = q[JOINT_IDS] - self.offset
            speed = dq[JOINT_IDS]
            obs = np.r_[s[76:79], gravity, command, phase, offset, speed, self.action, .73]
            self.action = self.net.run(None, {"obs": obs[None].astype(np.float32)})[0][0]
            self.desired = self.offset[:13] + self.scale * self.action
        torque = np.zeros(29)
        torque[:13] = self.kp * (self.desired - q[:13]) - self.kd * dq[:13]
        torque[13:15] = -140. * q[13:15] - 7. * dq[13:15]
        return torque
