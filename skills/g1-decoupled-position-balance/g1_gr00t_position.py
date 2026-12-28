"""GR00T decoupled lower-body policy adapter for the public 50 Hz position bridge."""
from collections import deque
from pathlib import Path
import hashlib
import numpy as np
import yaml
from locomotion import PositionGait
from onnx_gait import BODY_JOINTS
from prepare import load_runtime

WEIGHTS = {
    'balance':'f645da599d4ca3d29ed273c8f4712620bb680d34977469ca3aeabe5bb9631c18',
    'walk':'7c82255b6905ffcc4468fa7f8ddcf7b70db168cf1042107ccab887cb6a8e5407',
}

class DecoupledPosition:
    def __init__(self, actuators, resources):
        resources=Path(resources)
        config_path=resources/'source/decoupled_wbc/sim2mujoco/resources/robots/g1/g1_gear_wbc.yaml'
        conf=yaml.safe_load(config_path.read_text())
        self.c=conf
        names=[a['name'] for a in actuators]
        self.ids=np.array([names.index(n) for n in BODY_JOINTS])
        self.lower=self.ids[:15]
        self.upper=np.array([i for i,n in enumerate(names) if n not in BODY_JOINTS[:15]])
        self.default=np.r_[conf['default_angles'],np.zeros(14)]
        self.kp=np.asarray(conf['kps'])
        self.kd=np.asarray(conf['kds'])
        self.servo_p=np.array([actuators[i]['kp'] for i in self.lower])
        self.servo_d=np.array([actuators[i]['kv'] for i in self.lower])
        self.force=np.array([actuators[i]['actuator_force_range'] for i in self.lower])
        self.limits=np.array([a['command_range'] for a in actuators])
        load_runtime()
        import onnxruntime as ort
        opts=ort.SessionOptions()
        opts.intra_op_num_threads=1
        opts.inter_op_num_threads=1
        self.nets={}
        for mode,digest in WEIGHTS.items():
            path=resources/(mode+'.onnx')
            if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
                raise ValueError('GR00T checkpoint SHA-256 mismatch')
            net=ort.InferenceSession(str(path),opts,providers=['CPUExecutionProvider'])
            if net.get_inputs()[0].shape[-1]!=516 or net.get_outputs()[0].shape[-1]!=15:
                raise ValueError('Expected 516 observations and 15 lower-body actions')
            self.nets[mode]=net
        self.reset()

    def reset(self):
        self.history=deque(maxlen=6)
        self.previous=np.zeros(15)
        self.last=None

    def command(self,state,velocity,upper,initial,blend,height=.77,rpy=(0.,0.,0.)):
        q=state.q[self.ids]
        dq=state.dq[self.ids]
        obs=np.r_[velocity*np.asarray(self.c['cmd_scale']),height,rpy,
                  state.omega*self.c['ang_vel_scale'],-state.rotation[2],
                  q-self.default,dq*self.c['dof_vel_scale'],self.previous].astype(np.float32)
        if self.last is not None and not 0 < state.stamp_ns-self.last <= 40_000_000:
            raise RuntimeError(f'GR00T temporal inputs jumped: {state.stamp_ns-self.last} ns')
        self.last=state.stamp_ns
        if not self.history:
            self.history.extend([obs]*6)
        else:
            self.history.append(obs)
        net=self.nets['balance' if np.linalg.norm(velocity)<=.05 else 'walk']
        action=net.run(None,{net.get_inputs()[0].name:np.concatenate(self.history)[None]})[0][0]
        if action.shape!=(15,) or not np.all(np.isfinite(action)):
            raise ValueError('Invalid GR00T action')
        self.previous=action
        ref=self.default[:15]+self.c['action_scale']*action
        torque=np.clip(self.kp*(ref-q[:15])-self.kd*dq[:15],*self.force.T)
        equivalent=q[:15]+(torque+.90*self.servo_d*dq[:15])/self.servo_p
        target=np.asarray(upper).copy()
        target[self.lower]=(1.-blend)*initial[self.lower]+blend*equivalent
        return np.clip(target,*self.limits.T)
