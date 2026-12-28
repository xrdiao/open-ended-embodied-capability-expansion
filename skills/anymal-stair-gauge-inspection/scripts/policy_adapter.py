"""CPU inference for the Isaac Lab direct rough-terrain ANYmal-C checkpoint."""
from pathlib import Path
import numpy as np
try:
    import onnxruntime as ort
except ModuleNotFoundError as exc:
    if exc.name != 'onnxruntime':
        raise
    import numpy_onnx as ort


NOMINAL = np.array([0,0,0,0,.4,-.4,.4,-.4,-.8,.8,-.8,.8], dtype=float)
LOW = np.array([-.72,-.72,-.49,-.49,*([-2.7]*8)])+.012
HIGH = np.array([.49,.49,.72,.72,*([2.7]*8)])-.012
XX, YY = np.meshgrid(np.linspace(-.8,.8,17),np.linspace(-.5,.5,11),indexing="xy")
RAYS = np.column_stack([XX.ravel(),YY.ravel()])


def yaw_of(rot):
    return float(np.arctan2(rot[1,0],rot[0,0]))


def yaw_matrix(rot):
    t = yaw_of(rot)
    return np.array([[np.cos(t),-np.sin(t)],[np.sin(t),np.cos(t)]])


def wrap(angle):
    return (angle+np.pi)%(2*np.pi)-np.pi


class Policy:
    def __init__(self, graph, terrain):
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(str(Path(graph)),sess_options=options,providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name
        if self.session.get_inputs()[0].shape != [1,235] or self.session.get_outputs()[0].shape != [1,12]:
            raise ValueError("Checkpoint does not match the direct rough terrain I/O contract")
        self.terrain = terrain
        self.previous = np.zeros(12)

    def target(self, state, cmd):
        xy = state["pos"][:2] + RAYS @ yaw_matrix(state["rot"]).T
        heights = np.clip(state["pos"][2]-self.terrain.height(xy)-.5,-1.,1.)
        observation = np.concatenate((state["v"],state["omega"],-state["rot"][2],cmd,
                                      state["q"]-NOMINAL,state["dq"],heights,self.previous))
        out = self.session.run([self.output_name],{self.input_name:observation[None,:].astype(np.float32)})[0][0]
        if not np.all(np.isfinite(out)):
            raise FloatingPointError("Non-finite policy output")
        self.previous = out.copy()
        return np.clip(NOMINAL+.5*np.clip(out,-4.,4.),LOW,HIGH)
