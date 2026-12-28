from collections import deque
from pathlib import Path

import numpy as np
import onnxruntime as ort

ORDER = np.array([0,6,12,1,7,13,2,8,14,3,9,15,22,4,10,16,23,5,11,17,24,18,25,19,26,20,27,21,28])
DEFAULT = np.array([-.1,-.1,0,0,0,0,0,0,0,.3,.3,.3,.3,-.2,-.2,.25,-.25,0,0,0,0,.97,.97,.15,-.15,0,0,0,0])
KP = np.array([100,100,100,150,40,40]*2+[200]*3+[40]*14)
KD = np.array([2,2,2,4,2,2]*2+[5]*3+[10]*14)
LIMIT = np.array([88,139,88,139,50,50]*2+[88,50,50]+[25,25,25,25,25,5,5]*2)

class Walker:
    def __init__(self):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(Path(__file__).with_name('walk.onnx')), options, providers=['CPUExecutionProvider'])
        self.input = self.session.get_inputs()[0].name
        self.action = np.zeros(29)
        self.history = None
        self.position = np.zeros(29)

    def update(self, state, rotation, command):
        q = state[8:37]
        dq = state[43:72]
        samples = (
            state[40:43] * .2,
            -rotation[2],
            command,
            q[ORDER] - DEFAULT,
            dq[ORDER] * .05,
            self.action,
        )
        if self.history is None:
            self.history = [deque([sample] * 5, maxlen=5) for sample in samples]
        else:
            for history, sample in zip(self.history, samples):
                history.append(sample)
        observation = np.concatenate([np.concatenate(history) for history in self.history]).astype(np.float32)
        self.action = self.session.run(None, {self.input: observation[None]})[0][0]
        self.position[ORDER] = DEFAULT + .25 * self.action
        return self.position.copy()
