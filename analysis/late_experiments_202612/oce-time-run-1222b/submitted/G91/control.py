import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from model import make_model, Q0, TAU_LIMIT, LEG_LIMITS

IDENTITY=np.eye(3)
LEG_DOF=[slice(6,12),slice(12,18)]

def orientation_error(desired, current):
    return Rotation.from_matrix(desired @ current.T).as_rotvec()

def smooth(v):
    v=np.clip(v,0.,1.)
    return v**3*(10+v*(-15+6*v))

def blend(a,b,f):
    return a+(b-a)*smooth(f)

class Controller:
    def __init__(self):
        self.m=make_model()
        self.d=mj.MjData(self.m)
        self.jac=np.zeros((2,6,35))
        self.armp=np.zeros((2,3,35))
        self.armr=np.zeros((2,3,35))
        self.force=np.empty(35)
        self.desired_acc=np.zeros(35)
        self.velacc=np.zeros((2,6))
        self.last_jac=np.zeros((2,6,35))
        self.footrot=[IDENTITY.copy(),IDENTITY.copy()]
        self.initialized=False
        self.integral=np.zeros(3)
        self.legs=mj.MjData(self.m)
        self.leg_goal=Q0[:12].copy()
        self.leg_goal_vel=np.zeros(12)
        self.walk_counter=0
        self.last_torque=np.zeros(29)
        self.leg_jac=np.zeros((6,35))

    def read(self,s):
        d=self.d
        d.qpos[:7]=s[1:8]
        d.qpos[7:]=s[8:37]
        d.qvel[:6]=s[37:43]
        d.qvel[6:]=s[43:72]
        mj.mj_kinematics(self.m,d)
        mj.mj_comPos(self.m,d)
        mj.mj_comVel(self.m,d)
        mj.mj_subtreeVel(self.m,d)
        for k,J in enumerate(self.jac):
            mj.mj_jacSite(self.m,d,J[:3],J[3:],k)
        if self.initialized:
            slope=np.einsum('kij,j->ki',self.jac-self.last_jac,d.qvel)*500
            self.velacc=.65*self.velacc+.35*slope
        self.last_jac[:]=self.jac
        if not self.initialized:
            self.anchor=d.site_xpos[:2].copy()
            self.anchor[:,2]=.005
            self.initialized=True

    def walking_posture(self,pos,rot,feet):
        if self.walk_counter==0:
            self.leg_goal=self.d.qpos[7:19].copy()
        if self.walk_counter%4==0:
            d=self.legs
            d.qpos[:]=self.d.qpos
            d.qpos[:3]=pos
            d.qpos[3:7]=Rotation.from_matrix(rot).as_quat(scalar_first=True)
            d.qpos[7:19]=self.leg_goal
            weight=np.array([1.5,1.5,1.5,.28,.38,.28])
            old=self.leg_goal.copy()
            for _ in range(4):
                mj.mj_kinematics(self.m,d)
                mj.mj_comPos(self.m,d)
                for k,sl in enumerate(LEG_DOF):
                    J=self.leg_jac
                    mj.mj_jacSite(self.m,d,J[:3],J[3:],k)
                    j=J[:,sl]*weight[:,None]
                    goal=np.r_[feet[k]-d.site_xpos[k],
                               orientation_error(self.footrot[k],d.site_xmat[k].reshape(3,3))]
                    qsl=slice(sl.start+1,sl.stop+1)
                    lim=LEG_LIMITS[sl.start-6:sl.stop-6]
                    dq=np.linalg.solve(j.T@j+np.eye(6)*.002,j.T@(weight*goal))
                    d.qpos[qsl]=np.clip(d.qpos[qsl]+np.clip(dq,-.14,.14),lim[:,0]+.018,lim[:,1]-.018)
            self.leg_goal=d.qpos[7:19].copy()
            self.leg_goal_vel=.68*self.leg_goal_vel+.32*np.clip((self.leg_goal-old)/.008,-5.,5.)
        self.walk_counter+=1

    def walking_accel(self,j,equ,sl):
        d=self.d
        leg=slice(sl.start-6,sl.stop-6)
        q=d.qpos[sl.start+1:sl.stop+1]
        dq=d.qvel[sl]
        target=100.*(self.leg_goal[leg]-q)+19.*(self.leg_goal_vel[leg]-dq)
        weight=np.array([1.4,1.4,1.4,.15,.23,.20])
        jw=j*weight[:,None]
        reg=np.array([.016,.025,.026,.017,.016,.026])
        A=jw.T@jw+np.diag(reg)
        b=jw.T@(equ*weight)+reg*target
        lim=LEG_LIMITS[leg]
        lo=np.clip(220.*(lim[:,0]+.022-q)-25.*dq,-95.,95.)
        hi=np.clip(220.*(lim[:,1]-.022-q)-25.*dq,-95.,95.)
        a=np.linalg.solve(A,b)
        active=np.ones(6,dtype=bool)
        for _ in range(6):
            violation=np.maximum(a-hi,lo-a)
            violation[~active]=0.
            i=np.argmax(violation)
            if violation[i]<.001:
                break
            active[i]=False
            a[i]=np.clip(a[i],lo[i],hi[i])
            a[active]=np.linalg.solve(A[np.ix_(active,active)],b[active]-A[np.ix_(active,~active)]@a[~active])
        return a

    def move(self,pos,rot,upper,feet=None,support=(True,True),
             velocity=None,footvel=None,accel=None,footaccel=None,
             uppervel=None,box_mass=0.,hand_forces=None,walking=False,centroid=None,sliding=None):
        d=self.d
        if feet is None:
            feet=self.anchor
        if velocity is None:
            velocity=np.zeros(3)
        if accel is None:
            accel=np.zeros(3)
        if footvel is None:
            footvel=np.zeros((2,3))
        if footaccel is None:
            footaccel=np.zeros((2,3))
        if uppervel is None:
            uppervel=np.zeros(17)
        if walking:
            self.walking_posture(pos,rot,feet)
        current=d.xmat[1].reshape(3,3)
        qdd=self.desired_acc
        kp_pos=np.array([95.,110.,220.])
        kd_pos=np.array([19.,21.,27.])
        error=pos-d.qpos[:3]
        self.integral=np.clip(self.integral+.002*error,[-.10,-.10,-.045],[.10,.10,.045])
        qdd[:3]=np.clip(accel+kp_pos*error+kd_pos*(velocity-d.qvel[:3])+np.array([35.,40.,45.])*self.integral,-30,30)
        qdd[3:6]=np.clip(current.T@orientation_error(rot,current)*210.-26.*d.qvel[3:6],-80.,80.)
        kp_upper=np.array([130,150,160]+[150,150,110,160,120,130,130]*2)
        kd_upper=np.array([17,18,19]+[19,19,15,20,15,16,16]*2)
        qdd[18:]=np.clip(kp_upper*(upper-d.qpos[19:])+kd_upper*(uppervel-d.qvel[18:]),-240,240)
        for k,(J,sl) in enumerate(zip(self.jac,LEG_DOF)):
            v=J@d.qvel
            kp_xyz,kd_xyz,kp_rot,kd_rot=(245.,29.,155.,22.) if walking else (235.,27.,220.,26.)
            a=np.r_[footaccel[k]+kp_xyz*(feet[k]-d.site_xpos[k])+kd_xyz*(footvel[k]-v[:3]),
                    kp_rot*orientation_error(self.footrot[k],d.site_xmat[k].reshape(3,3))-kd_rot*v[3:]]
            equ=a-self.velacc[k]-J[:,:6]@qdd[:6]
            j=J[:,sl]
            if walking:
                qdd[sl]=self.walking_accel(j,equ,sl)
            else:
                qdd[sl]=np.clip(np.linalg.solve(j.T@j+np.diag([.0008,.0006,.00015,.0008,.0008,.0003]),j.T@equ),-130,130)
        d.qacc[:]=qdd
        mj.mj_rne(self.m,d,1,self.force)
        force=self.force.copy()
        force[6:]+=.12*d.qvel[6:]
        if hand_forces is not None or box_mass:
            for k in range(2):
                jp=self.armp[k]
                jr=self.armr[k]
                mj.mj_jacSite(self.m,d,jp,jr,k+2)
                applied=np.array([0.,0.,box_mass*4.905])
                if hand_forces is not None:
                    applied+=hand_forces[k]
                force+=jp.T@applied
        reaction=force[:3].copy()
        if centroid is not None:
            com_pos,com_vel,com_goal=centroid
            relative_vel=com_vel[:2]-d.qvel[:2]
            qdd_offset=-.35*kd_pos[:2]*relative_vel
            reaction[:2]+=self.m.body_mass.sum()*qdd_offset
            com_acc=accel[:2]+58.*(com_goal[:2]-com_pos[:2])+15.*(velocity[:2]-com_vel[:2])
            reaction[:2]=.39*reaction[:2]+.61*(self.m.body_mass.sum()+box_mass)*com_acc
        reaction[2]=np.clip(reaction[2],65.,750.)
        reaction[:2]=np.clip(reaction[:2],-.65*reaction[2],.65*reaction[2])
        moment=current@force[3:6]+np.cross(d.qpos[:3],force[:3])
        if centroid is not None:
            angle=orientation_error(rot,current)
            omega=current@d.qvel[3:6]
            angular_control=np.array([49.,54.,12.])*angle-np.array([9.,10.,3.])*omega
            inferred=moment-np.cross(com_pos,force[:3])
            moment=np.cross(com_pos,reaction)+.48*inferred+.52*angular_control
        else:
            moment+=np.cross(d.qpos[:3],reaction-force[:3])
        cop=np.array([-moment[1],moment[0]])/reaction[2]
        active=np.flatnonzero(support)
        contacts=feet.copy()
        if centroid is not None:
            contacts[:,:2]=.35*feet[:,:2]+.65*d.site_xpos[:2,:2]
        sites=contacts[active]
        if len(active)==1:
            weights=np.ones(1)
        else:
            w=np.clip((cop[1]-sites[1,1])/(sites[0,1]-sites[1,1]),0.,1.)
            w=.01+.98*w
            weights=np.array([w,1.-w])
        traction=None
        yaw_correction=0.
        if sliding is not None:
            sk,direction,strength=sliding
            stance=1-sk
            reduced=max(.045,weights[sk]*(1.-.58*strength))
            weights[sk]=reduced
            weights[1-sk]=1.-reduced
            amount=min(.66*weights[sk]*reaction[2],16.)*strength
            traction=direction[:2]*amount
            diff=contacts[stance,:2]-contacts[sk,:2]
            yaw_correction=diff[0]*traction[1]-diff[1]*traction[0]
        center=weights@sites
        offset=np.clip(cop-center[:2],[-.044,-.020],[.110,.020])
        for k,w in zip(active,weights):
            site=d.site_xpos[k]
            goal=np.r_[contacts[k,:2]+offset,.0]
            r=w*reaction
            if traction is not None:
                r[:2]+=(1 if k!=sk else -1)*traction
            tau=np.cross(goal-site,r)
            yaw_limit=14. if sliding is not None else (6. if walking else 9.)
            tau[2]+=w*np.clip(moment[2]-cop[0]*reaction[1]+cop[1]*reaction[0]-yaw_correction,-yaw_limit,yaw_limit)
            force-=self.jac[k].T@np.r_[r,tau]
        torque=force[6:].copy()
        if walking:
            gains=np.array([15.,20.,15.,17.,6.,7.]*2)
            damping=np.array([2.6,3.2,2.5,2.6,1.2,1.4]*2)
            delta=self.leg_goal-d.qpos[7:19]
            torque[:12]+=gains*delta+damping*(self.leg_goal_vel-d.qvel[6:18])
            torque[:12]+=.025*qdd[6:18]
            if sliding is not None:
                k,_,strength=sliding
                sl=slice(6*k,6*k+6)
                error=feet[k]-d.site_xpos[k]
                slide_force=np.clip(np.array([185.,150.,0.])*error,[-26.,-22.,0.],[26.,22.,0.])
                torque[sl]+=strength*self.jac[k,:3,LEG_DOF[k]].T@slide_force
        upper_kp=np.array([30.,40.,42.]+[55.,55.,42.,46.,15.,18.,16.]*2)
        upper_kd=np.array([2.5,3.,3.]+[3.7,3.6,2.7,3.2,1.25,1.2,1.15]*2)
        torque[12:]+=upper_kp*(upper-d.qpos[19:])+upper_kd*(uppervel-d.qvel[18:])
        if walking:
            torque=.62*torque+.38*self.last_torque
        self.last_torque=np.clip(torque,-TAU_LIMIT,TAU_LIMIT)
        return self.last_torque.copy()

