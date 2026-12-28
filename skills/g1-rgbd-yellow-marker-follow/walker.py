"""Unitree RL Lab G1 29-DoF velocity policy, with a bounded camera pitch bias."""
from collections import deque
from pathlib import Path
import numpy as np
import onnxruntime as ort
import yaml


def down_vector(quaternion):
    w, x, y, z = quaternion
    return np.array([2 * (w*y - x*z), -2 * (w*x + y*z), 2 * (x*x + y*y)-1],
                    dtype=np.float32)


class Walker:
    def __init__(self, cache):
        cache = Path(cache)
        config = yaml.safe_load((cache / 'unitree-rl-lab-g1-29-deploy.yaml').read_text())
        self.order = np.array(config['joint_ids_map'])
        self.kp = np.array(config['stiffness'])
        self.kd = np.array(config['damping'])
        self.dt = float(config['step_dt'])
        self.home = np.array(config['default_joint_pos'], dtype=np.float32)
        self.scales = [np.array(term['scale'], dtype=np.float32)
                       for term in config['observations'].values()]
        self.history = [deque(maxlen=term['history_length'])
                        for term in config['observations'].values()]
        action = config['actions']['JointPositionAction']
        self.offset = np.array(action['offset'], dtype=np.float32)
        self.scale = np.array(action['scale'], dtype=np.float32)
        self.last = np.zeros(29, np.float32)
        self.pitch_index = int(np.flatnonzero(self.order == 14)[0])
        self.pitch = 0.0
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(cache / 'unitree-rl-lab-g1-29-velocity.onnx'), options,
            providers=['CPUExecutionProvider'])

    def step(self, q, dq, gyro, quaternion, command, camera_pitch_bias):
        self.pitch += float(np.clip(camera_pitch_bias-self.pitch, -0.008, 0.008))
        relative = np.asarray(q, np.float32)[self.order] - self.home
        relative[self.pitch_index] -= self.pitch
        terms = [gyro, down_vector(quaternion), command, relative,
                 np.asarray(dq)[self.order], self.last]
        for history, scale, term in zip(self.history, self.scales, terms):
            value = np.asarray(term, dtype=np.float32) * scale
            if not history:
                history.extend([value] * history.maxlen)
            else:
                history.append(value)
        obs = np.concatenate([np.concatenate(term) for term in self.history])[None]
        self.last = self.session.run(['actions'], {'obs': obs})[0][0]
        target = self.offset + self.scale * self.last
        target[self.pitch_index] += self.pitch
        dds_target = np.empty(29, np.float32)
        dds_target[self.order] = target
        return dds_target

