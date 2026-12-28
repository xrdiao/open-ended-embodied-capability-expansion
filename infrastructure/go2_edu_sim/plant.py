"""Go2 EDU firmware-surrogate plant: public SDK order, local 500 Hz PD.
No task, goals, map or reference trajectory enters the controller.
The vendor firmware is closed; this is an independently versioned simulation.
"""
from pathlib import Path
import numpy as np
import mujoco
import onnxruntime as ort
import sys
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]
RECORD=ROOT/'robots/go2'
sys.path.insert(0,str(ROOT/'infrastructure'))
from go2_onboard_state_v2 import OnboardStateModel
DT=.002
POLICY_LEGS=('FL','FR','RL','RR')
SDK_LEGS=('FR','FL','RR','RL')
AXES=('hip','thigh','calf')
NAMES=[f'{leg}_{axis}' for leg in POLICY_LEGS for axis in AXES]
SDK_NAMES=[f'{leg}_{axis}' for leg in SDK_LEGS for axis in AXES]
SDK_INDEX=np.array([NAMES.index(n) for n in SDK_NAMES])
NOMINAL=np.array([.1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5])
REST=np.tile([0.,.9,-1.8],4)
SRC_LIMIT=np.tile([23.7,23.7,45.43],4)
# Simulation-specific envelopes, not vendor speed specifications.
SPEED_LIMITS={-1:np.array([.35,.22,.45]),0:np.array([.55,.35,.65]),1:np.array([.65,.40,.75])}
class VelocityPolicy:
    def __init__(self,path):
        o=ort.SessionOptions();o.intra_op_num_threads=1;o.inter_op_num_threads=1
        self.net=ort.InferenceSession(str(path),sess_options=o,providers=['CPUExecutionProvider'])
        assert self.net.get_inputs()[0].shape==[1,225]
        self.history=np.zeros((5,45),np.float32);self.action=np.zeros(12,np.float32)
    def reset(self):self.history.fill(0);self.action.fill(0)
    def target(self,q,dq,gravity,gyro,cmd):
        frame=np.r_[gyro*.25,gravity,cmd*np.array([2,2,.25]),q-NOMINAL,.05*dq,self.action]
        self.history[:-1]=self.history[1:];self.history[-1]=frame
        obs=np.concatenate([self.history[:,a:b].reshape(-1) for a,b in ((0,3),(3,6),(6,9),(9,21),(21,33),(33,45))])[None]
        self.action=self.net.run(['actions'],{'obs':obs.astype(np.float32)})[0][0]
        if not np.isfinite(self.action).all():raise RuntimeError('non-finite policy action')
        return NOMINAL+.25*self.action
class Plant:
    def __init__(self,model,policy_path,seed=1):
        self.m=model;self.d=mujoco.MjData(model);self.policy=VelocityPolicy(policy_path)
        assert abs(model.opt.timestep-DT)<1e-9 and model.nu==12
        self.qi=np.array([int(model.joint(n+'_joint').qposadr[0]) for n in NAMES])
        self.vi=np.array([int(model.joint(n+'_joint').dofadr[0]) for n in NAMES])
        self.ai=np.array([model.actuator(n).id for n in NAMES]);self.base=model.body('base').id
        self.jrange=np.array([model.joint(n+'_joint').range for n in NAMES])
        self.limit=np.minimum(SRC_LIMIT,model.actuator_ctrlrange[self.ai,1])
        self.damp_delta=model.dof_damping[self.vi]-.001
        mujoco.mj_resetDataKeyframe(model,self.d,0);self.d.ctrl[:]=0
        mujoco.mj_forward(model,self.d)
        self.mode='sport';self.phase='down';self.start_time=0.;self.start_q=self.q.copy()
        self.target=REST.copy();self.cmd=np.zeros(3);self.filtered_cmd=np.zeros(3);self.command_at=-1e9
        self.low=None;self.low_at=-1e9;self.ticks=0;self.peak_tilt=0.;self.error=0
        self.avoid=False;self.remote_api=False;self.speed_level=0
        self.counters={'accepted_low':0,'rejected_low':0,'low_watchdog':0,'move_watchdog':0,'policy_updates':0}
        self.foot_sites=[model.site('contact_'+leg).id for leg in SDK_LEGS]
        self.foot_sensors=[model.sensor('foot_touch_'+leg).id for leg in SDK_LEGS]
        self.sensor=OnboardStateModel(model,seed);self.estimate=self.sensor.sample(self.d)
        self.initial_height=self.height_estimate()
    @property
    def q(self):return self.d.qpos[self.qi]
    @property
    def dq(self):return self.d.qvel[self.vi]
    def body_rotation(self):return self.d.xmat[self.base].reshape(3,3)
    def imu(self):
        return self.d.sensor('imu_gyro').data.copy(),self.d.sensor('imu_accel').data.copy()
    def feet(self):
        return np.array([self.d.sensordata[self.m.sensor_adr[i]] for i in self.foot_sensors])
    def height_estimate(self):
        R=self.body_rotation();foot=(self.d.site_xpos[self.foot_sites]-self.d.xpos[self.base])@R
        g=Rotation.from_quat(self.estimate.base_quaternion).as_matrix()[2]
        return max(0.,float(-np.median(foot@g))+.022)
    def transition(self,phase):
        self.phase=phase;self.start_time=float(self.d.time);self.start_q=self.q.copy();self.cmd[:]=0;self.filtered_cmd[:]=0
        self.policy.reset()
    def select(self,sport):
        if sport:
            if self.mode!='sport':self.mode='sport';self.low=None;self.transition('down')
        else:
            self.mode='low';self.low=None;self.cmd[:]=0;self.filtered_cmd[:]=0;self.phase='damp'
    def stand(self):
        if self.mode!='sport' or self.tilt()>35:return False
        self.transition('rise');return True
    def down(self):
        if self.mode!='sport':return False
        self.transition('lower');return True
    def set_speed_level(self,level):
        if type(level) is not int or level not in SPEED_LIMITS:return False
        self.speed_level=level
        limit=SPEED_LIMITS[level]
        self.cmd=np.clip(self.cmd,-limit,limit)
        return True
    def move(self,cmd):
        if self.mode!='sport' or self.phase not in ('stand','move'):return False
        a=np.asarray(cmd,float)
        if a.shape!=(3,) or not np.isfinite(a).all():return False
        limit=SPEED_LIMITS[self.speed_level]
        self.cmd=np.clip(a,-limit,limit);self.command_at=float(self.d.time)
        self.phase='move' if np.linalg.norm(self.cmd)>1e-5 else 'stand'
        return True
    def stop(self):
        if self.mode!='sport':return False
        self.cmd[:]=0
        if self.phase in ('move','stand'):self.phase='stand'
        return True
    def tilt(self):
        return float(np.degrees(np.arccos(np.clip(self.body_rotation()[2,2],-1,1))))
    def lowcmd(self,msg,crc):
        if self.mode!='low' or list(msg.head)!=[0xfe,0xef] or msg.level_flag!=0xff or crc.Crc(msg)!=msg.crc:
            self.counters['rejected_low']+=1;return False
        a=np.array([[x.q,x.dq,x.tau,x.kp,x.kd,x.mode] for x in msg.motor_cmd[:12]],float)
        if not np.isfinite(a).all() or np.any(a[:,3:5]<0) or np.any(a[:,3]>100) or np.any(a[:,4]>10) or not np.isin(a[:,5],[0,1]).all():
            self.counters['rejected_low']+=1;return False
        if np.any((a[:,3]>0)&(np.abs(a[:,0])>6)) or np.any((a[:,4]>0)&(np.abs(a[:,1])>100)):
            self.counters['rejected_low']+=1;return False
        self.low=a[np.argsort(SDK_INDEX)];self.low_at=float(self.d.time);self.counters['accepted_low']+=1;return True
    def torque(self,clear=True):
        q,dq=self.q,self.dq
        if self.mode=='low':
            if self.low is None or self.d.time-self.low_at>.5:
                if self.low is not None:self.counters['low_watchdog']+=1;self.low=None
                return np.clip(-2*dq,-self.limit,self.limit)
            a=self.low;return np.clip((a[:,2]+a[:,3]*(a[:,0]-q)+a[:,4]*(a[:,1]-dq))*(a[:,5]==1),-self.limit,self.limit)
        if self.phase=='damp':return np.clip(-2*dq,-self.limit,self.limit)
        if self.phase in ('rise','lower'):
            u=np.clip((self.d.time-self.start_time)/2.6,0,1);f=u*u*(3-2*u)
            target=self.start_q*(1-f)+(NOMINAL if self.phase=='rise' else REST)*f
            tau=np.clip(55*(target-q)-2*dq,-self.limit,self.limit)
            if u>=1:
                self.phase='stand' if self.phase=='rise' else 'down';self.policy.reset();self.target=target.copy()
            return tau
        if self.phase=='down':return np.clip(35*(REST-q)-1.8*dq,-self.limit,self.limit)
        if self.d.time-self.command_at>.4 and np.any(self.cmd):
            self.cmd[:]=0;self.phase='stand';self.counters['move_watchdog']+=1
        desired=self.cmd if clear else np.zeros(3)
        self.filtered_cmd+=np.clip(desired-self.filtered_cmd,-.002,.002)
        if self.ticks%10==0:
            measured=Rotation.from_quat(self.estimate.base_quaternion).as_matrix()
            self.target=self.policy.target(q,dq,-measured[2],self.estimate.angular,self.filtered_cmd)
            self.target=np.clip(self.target,self.jrange[:,0]+.02,self.jrange[:,1]-.02)
            self.counters['policy_updates']+=1
        raw=np.clip(20*(self.target-q)-.5*dq,-SRC_LIMIT,SRC_LIMIT)
        return np.clip(raw+self.damp_delta*dq,-self.limit,self.limit)
    def step(self,clear=True):
        # Physical safety is evaluated independently; no artificial task tilt gate.
        self.d.ctrl[self.ai]=self.torque(clear)
        mujoco.mj_step(self.m,self.d);self.ticks+=1
        # mj_step integrates qpos/qvel after evaluating derived body/IMU fields.
        # Refresh at the same acquisition instant before exposing the SDK state.
        mujoco.mj_forward(self.m,self.d)
        self.estimate=self.sensor.sample(self.d)
        self.peak_tilt=max(self.peak_tilt,self.tilt())
        if not np.isfinite(self.d.qpos).all():raise RuntimeError('non-finite physics')
