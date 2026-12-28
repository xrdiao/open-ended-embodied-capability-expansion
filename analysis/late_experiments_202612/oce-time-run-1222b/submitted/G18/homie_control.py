from collections import deque
from pathlib import Path

import numpy as np
import onnxruntime as ort

JOINTS = np.r_[np.arange(13), np.arange(15,29)]
DEFAULT = np.r_[[-.1,0.,0.,.3,-.2,0.]*2, np.zeros(15)]
KP = np.array([100,100,100,150,40,40]*2)
KD = np.array([2,2,2,4,2,2]*2)


class Homie:
    def __init__(self):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(Path(__file__).with_name('homie.onnx')),
                                            options, providers=['CPUExecutionProvider'])
        self.previous = np.zeros(12)
        self.history = deque(maxlen=6)
        self.target = DEFAULT[:12].copy()

    def update(self, state, rotation, command, height=.74):
        observation = np.r_[command*np.array([2.,2.,.25]),height,.5*state[40:43],
                            -rotation[2],state[8:37][JOINTS]-DEFAULT,
                            .05*state[43:72][JOINTS],self.previous].astype(np.float32)
        if not self.history:
            self.history.extend([observation]*6)
        else:
            self.history.append(observation)
        self.previous = self.session.run(None,{'input':np.concatenate(self.history)[None]})[0][0]
        self.target = DEFAULT[:12]+.25*self.previous

    def torque(self, state):
        return KP*(self.target-state[8:20])-KD*state[43:55]
