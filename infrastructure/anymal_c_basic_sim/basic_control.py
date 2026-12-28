"""Simulation-only actuator arbitration and generic joint command interface.
Reuses public upstream PPO/PD plant. No task data or vendor-private protocol.
"""
import numpy as np
from anymal_core import DEFAULT_Q_MJ, MJ_ORDER

class BasicControl:
    def __init__(self,m,d):
        self.m=m;self.d=d
        self.saved={name:getattr(m,name).copy() for name in
                    ('actuator_gainprm','actuator_biasprm','actuator_ctrlrange')}
        self.limit=np.max(np.abs(m.actuator_forcerange),axis=1)
        self.jrange=np.array([m.joint(n).range.copy() for n in MJ_ORDER])
        self.mode='high';self.phase='standing';self.low=None;self.low_at=-1e9
        self.transition_at=0.;self.start=d.qpos[7:].copy();self.target=DEFAULT_Q_MJ.copy()
        self.stats=dict(low_accepted=0,low_rejected=0,low_watchdog=0)
        self.direct=False
        # Symmetric bend around the public default pose; not an official motion primitive.
        self.crouch=DEFAULT_Q_MJ.copy()
        self.crouch[[1,4]]=1.0;self.crouch[[2,5]]=-2.0
        self.crouch[[7,10]]=-1.0;self.crouch[[8,11]]=2.0

    def set_direct(self,on):
        if self.direct==on:return
        if on:
            self.m.actuator_gainprm[:]=0;self.m.actuator_gainprm[:,0]=1
            self.m.actuator_biasprm[:]=0
            self.m.actuator_ctrlrange[:,0]=-self.limit;self.m.actuator_ctrlrange[:,1]=self.limit
        else:
            for n,a in self.saved.items():getattr(self.m,n)[:]=a
        self.d.ctrl[:]=0
        self.direct=on

    def enter_low(self):
        self.set_direct(True);self.mode='low';self.phase='damping';self.low=None
        self.low_at=-1e9
    def enter_high(self):
        self.low=None;self.set_direct(False);self.mode='high'
        self.pose('standing')
    def damping(self):
        self.enter_low()
    def pose(self,name):
        if self.mode!='high':return False
        self.set_direct(False)
        self.start=self.d.qpos[7:].copy()
        self.target=(DEFAULT_Q_MJ if name=='standing' else self.crouch).copy()
        self.transition_at=float(self.d.time)
        self.phase='raising' if name=='standing' else 'lowering'
        return True
    def low_command(self,values):
        a=np.asarray(values,dtype=float)
        if self.mode!='low' or a.shape!=(60,) or not np.isfinite(a).all():
            self.stats['low_rejected']+=1;return False
        q,dq,kp,kd,tau=a.reshape(5,12)
        if (np.any(kp<0) or np.any(kp>150) or np.any(kd<0) or np.any(kd>15) or
            np.any((kp>0)&((q<self.jrange[:,0])|(q>self.jrange[:,1]))) or
            np.any(np.abs(dq)>30) or np.any(np.abs(tau)>self.limit)):
            self.stats['low_rejected']+=1;return False
        self.low=a.reshape(5,12).copy();self.low_at=float(self.d.time)
        self.phase='joint_control';self.stats['low_accepted']+=1
        return True
    def apply(self,high_target):
        if self.mode=='low':
            if self.low is not None and self.d.time-self.low_at>.5:
                self.low=None;self.phase='damping';self.stats['low_watchdog']+=1
            q,dq=self.d.qpos[7:],self.d.qvel[6:]
            if self.low is None:tau=-2*dq
            else:
                qr,dr,kp,kd,ff=self.low
                tau=ff+kp*(qr-q)+kd*(dr-dq)
            self.d.ctrl[:]=np.clip(tau,-self.limit,self.limit)
            return
        if self.phase in ('raising','lowering'):
            u=float(np.clip((self.d.time-self.transition_at)/2.6,0,1))
            f=u*u*(3-2*u)
            self.d.ctrl[:]=self.start+(self.target-self.start)*f
            if u>=1:self.phase='standing' if self.phase=='raising' else 'crouched'
        elif self.phase=='crouched':self.d.ctrl[:]=self.crouch
        else:self.d.ctrl[:]=np.clip(high_target,self.jrange[:,0],self.jrange[:,1])
