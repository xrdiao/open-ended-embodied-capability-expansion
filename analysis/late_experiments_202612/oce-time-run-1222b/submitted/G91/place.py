import numpy as np
from scipy.spatial.transform import Rotation
from control import smooth,blend
from walk import quintic

class Place:
    LOWER_TIME=2.48
    OPEN_TIME=.62

    def __init__(self,c,arms,state,marker,radius,half_size,waist,arm_pose):
        self.arms=arms
        self.feet=c.d.site_xpos[:2].copy()
        self.feet[:,2]=.005
        self.start_pos=state[1:4].copy()
        self.start_waist=waist.copy()
        self.start_arm=arm_pose.copy()
        self.arm=arm_pose.copy()
        self.arms.q[:]=arm_pose.reshape(2,7)
        self.start_rot=Rotation.from_quat(state[4:8],scalar_first=True)
        self.box_ref=state[79:82].copy()
        self.box_initial=Rotation.from_quat(state[82:86],scalar_first=True)
        self.box_goal=np.r_[marker[:2],half_size[2]-.001]
        self.box_goal[0]-=.035
        self.marker=marker
        self.radius=radius
        self.half_size=half_size
        self.offsets=self.box_initial.inv().apply(c.d.site_xpos[2:]-self.box_ref)
        self.wrist_rot=self.box_initial.inv()*Rotation.from_matrix(c.d.site_xmat[2:].reshape(2,3,3))
        self.side=np.array([1.,-1.])
        self.offsets[:,1]-=.030*self.side
        self.offsets[:,0]=np.clip(self.offsets[:,0],-.145,.083)
        self.offsets[:,2]=np.clip(self.offsets[:,2],.068,.18)
        footprint=self.feet.mean(axis=0)
        self.low_pos=np.array([self.start_pos[0]+.016,
                               np.clip(marker[1],footprint[1]-.028,footprint[1]+.028),.405])
        self.low_pitch=.405
        self.low_waist=np.array([0.,0.,.245])
        self.stable=0.
        self.settle_at=None
        self.release_at=None
        self.done=False
        self.box_error=np.zeros(3)
        self.box_error_i=np.zeros(3)
        self.succeeded=False
        self.released_stable=0.

    def update(self,t,c,state,box_speed,i):
        f,df,ddf=quintic(t,self.LOWER_TIME)
        delta=self.low_pos-self.start_pos
        p=self.start_pos+f*delta
        vel=df*delta
        accel=ddf*delta
        target_w=blend(self.start_waist,self.low_waist,t/self.LOWER_TIME)
        low_r=Rotation.from_euler('y',self.low_pitch)
        r=(Rotation.from_rotvec(f*(low_r*self.start_rot.inv()).as_rotvec())*self.start_rot)
        measured=state[79:82]
        measured_r=Rotation.from_quat(state[82:86],scalar_first=True).as_matrix()
        tilt=np.arccos(np.clip(measured_r[2,2],-1.,1.))
        bottom=measured[2]-np.abs(measured_r[2])@self.half_size
        distance=np.linalg.norm(measured[:2]-self.marker[:2])
        touched=bottom<.007 and measured[2]<self.half_size[2]+.058
        grounded=touched and measured[2]<self.half_size[2]+.018
        still=np.linalg.norm(box_speed)<.026
        if (self.settle_at is None and t>1.55 and touched and tilt<.46
                and distance<self.radius*.77 and np.linalg.norm(box_speed)<.142):
            self.settle_at=t
            c.walk_counter=0
            self.settle_body=state[1:4].copy()
            self.settle_rotation=Rotation.from_quat(state[4:8],scalar_first=True)
            self.settle_waist=state[20:23].copy()
            self.settle_arm=state[23:37].copy()
            self.soft_arm=self.settle_arm.copy()
            self.soft_arm[[1,8]]+=np.array([.29,-.29])
            self.soft_arm[[0,7]]+=.18
            self.soft_arm[[3,10]]+=.18
            self.withdrawn_arm=self.soft_arm.copy()
            self.withdrawn_arm[[1,8]]+=np.array([.26,-.26])
            self.withdrawn_arm[[0,7]]+=.29
            self.withdrawn_arm[[3,10]]+=.12
        soft=0. if self.settle_at is None else smooth((t-self.settle_at)/.42)
        if soft>.62 and grounded and still and distance<self.radius*.97 and tilt<.135:
            self.stable+=.002
        else:
            self.stable=0.
        if self.release_at is None and self.stable>.16:
            self.release_at=t
        opening=0. if self.release_at is None else smooth((t-self.release_at)/self.OPEN_TIME)
        released=self.release_at is not None and t-self.release_at>self.OPEN_TIME
        box_des=self.box_ref+f*(self.box_goal-self.box_ref)
        box_rot=Rotation.from_rotvec((1.-f)*self.box_initial.as_rotvec())
        offsets=self.offsets.copy()
        offsets[:,1]+=.090*self.side*opening
        box_err=box_des-measured
        self.box_error=.957*self.box_error+.043*np.clip(box_err,[-.10,-.10,-.105],[.10,.10,.10])
        if self.release_at is None:
            self.box_error_i=np.clip(self.box_error_i+.002*self.box_error,-.10,.10)
        correction=(.54*self.box_error+.34*self.box_error_i)*(1.-opening)
        if t>self.LOWER_TIME and not touched:
            correction[2]-=.022*smooth((t-self.LOWER_TIME)/.42)
        palm_center=box_des+correction+box_rot.apply(offsets)
        hand_r=(box_rot*self.wrist_rot).as_matrix()
        if self.settle_at is None:
            if i%4==0:
                self.arm=self.arms.solve(c.d.qpos,target_w,palm_center,hand_r,loops=8)
            q=blend(self.start_arm,self.arm,t/.37)
        else:
            lifting,lv,la=quintic(t-self.settle_at,1.22)
            feet_center=self.feet[:,:2].mean(axis=0)
            safe=np.r_[feet_center+np.array([-.036,0.]),.710]
            body_delta=safe-self.settle_body
            p=self.settle_body+lifting*body_delta
            vel=lv*body_delta
            accel=la*body_delta
            safe_rot=Rotation.from_euler('y',.035)
            r=Rotation.from_rotvec(lifting*(safe_rot*self.settle_rotation.inv()).as_rotvec())*self.settle_rotation
            target_w=self.settle_waist+lifting*(np.array([0.,0.,.065])-self.settle_waist)
            q=blend(self.settle_arm,self.soft_arm,(t-self.settle_at)/.49)
            q+=opening*(self.withdrawn_arm-self.soft_arm)
        if released:
            hand_delta=c.d.site_xpos[2:]-measured
            outside_y=self.side*hand_delta[:,1]>self.half_size[1]+.042
            outside_x=np.abs(hand_delta[:,0])>self.half_size[0]+.072
            outside_z=hand_delta[:,2]>self.half_size[2]+.075
            clear=np.all(outside_y | outside_x | outside_z)
            stable=grounded and np.linalg.norm(box_speed)<.019 and distance<self.radius and tilt<.09
            self.released_stable=self.released_stable+.002 if clear and stable else 0.
            self.succeeded=self.released_stable>.34
            self.done=self.released_stable>.52
        normal=box_rot.as_matrix()[:,1]
        force=np.array([-normal,normal])*22.*(1.-.96*soft)*(1.-opening)
        load=(1.-opening)*(1.-.96*soft)*(1.-.83*smooth((t-self.LOWER_TIME+.08)/.50))
        return p,r.as_matrix(),np.r_[target_w,q],vel,accel,force,load,distance,bottom,tilt
