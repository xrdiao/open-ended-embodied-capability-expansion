"""Public 29-DoF G1 velocity policy runtime with declarative deploy parameters."""
from collections import deque
from pathlib import Path
import numpy as np
import yaml

BODY_JOINTS = [
    f"{side}_{kind}_joint"
    for side in ("left", "right")
    for kind in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
] + [f"waist_{kind}_joint" for kind in ("yaw", "roll", "pitch")] + [
    f"{side}_{kind}_joint"
    for side in ("left", "right")
    for kind in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
                 "wrist_roll", "wrist_pitch", "wrist_yaw")
]


class VelocityGait:
    def __init__(self, onnx_path, cfg_path, actuators, stand, stiffness=1., compensation=.75, style="effective"):
        import onnxruntime as ort
        opts=ort.SessionOptions()
        opts.intra_op_num_threads=1
        opts.inter_op_num_threads=1
        self.net=ort.InferenceSession(str(onnx_path),opts,providers=["CPUExecutionProvider"])
        cfg=yaml.safe_load(Path(cfg_path).read_text())
        self.order=np.array(cfg["joint_ids_map"])
        if sorted(self.order.tolist())!=list(range(29)) or len(actuators)!=29 or cfg["step_dt"]!=.02:
            raise ValueError("Expected 29 joint IDs and 50 Hz")
        if [joint["name"] for joint in actuators] != BODY_JOINTS:
            raise ValueError("Actuators must be in the documented Unitree G1 canonical order")
        self.offset=np.array(cfg["default_joint_pos"])
        self.scale=np.array(cfg["actions"]["JointPositionAction"]["scale"])
        self.previous=np.zeros(29)
        self.keys=["base_ang_vel","projected_gravity","velocity_commands","joint_pos_rel","joint_vel_rel","last_action"]
        if list(cfg["observations"])!=self.keys:
            raise ValueError("Unexpected observation ordering")
        self.obs=cfg["observations"]
        self.history=[deque(maxlen=self.obs[k]["history_length"]) for k in self.keys]
        self.gain_p=np.array(cfg["stiffness"])
        self.gain_d=np.array(cfg["damping"])
        self.p=np.array([a["kp"] for a in actuators]); self.d=np.array([a["kv"] for a in actuators])
        self.force=np.array([a["actuator_force_range"] for a in actuators])
        self.limits=np.array([a["command_range"] for a in actuators])
        self.stand=np.array(stand); self.stiffness=stiffness; self.compensation=compensation; self.style=style

    def reset(self):
        self.previous.fill(0.)
        for history in self.history:
            history.clear()

    def command(self,q,dq,up_body,omega,vel,t,blend):
        terms=(omega,-np.asarray(up_body),vel,q[self.order]-self.offset,dq[self.order],self.previous)
        for key,history,value in zip(self.keys,self.history,terms):
            scaled=np.asarray(value)*self.obs[key]["scale"]
            if not history:
                history.extend([scaled]*history.maxlen)
            else:
                history.append(scaled)
        buf=np.concatenate([np.concatenate(h) for h in self.history]).astype(np.float32)
        action=self.net.run(None,{self.net.get_inputs()[0].name:buf[None]})[0][0]
        if action.shape!=(29,) or not np.isfinite(action).all():
            raise ValueError("Expected finite 29-way action")
        self.previous=action.copy()
        policy=np.empty(29)
        policy[self.order]=self.offset+self.scale*np.clip(action,-8.,8.)
        if self.style=="direct":
            pose=policy
        elif self.style=="stand":
            pose=self.stand
        else:
            tau=self.stiffness*self.gain_p*(policy-q)-self.gain_d*dq
            tau=np.clip(tau,self.force[:,0]*.95,self.force[:,1]*.95)
            pose=q+(tau+self.compensation*self.d*dq)/self.p
        pose=(1.-blend)*self.stand+blend*pose
        return np.clip(pose,self.limits[:,0],self.limits[:,1])
