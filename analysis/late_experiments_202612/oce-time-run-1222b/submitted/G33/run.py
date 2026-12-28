import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
from g1 import states,send
import numpy as np,sys,json
from model import Robot,ik,log,rx,ry,rz,Rotation

DT=.002
with open("target.json") as f:
    TARGET=json.load(f)
MARK=np.array(TARGET["center_m"][:2])
RADIUS=TARGET["radius_m"]
HALF=.5*np.array(TARGET["box_dimensions_m"])
Q0=np.array([-.2,.15,0,.4,-.2,0,-.2,-.15,0,.4,-.2,0]+[0]*3+[0,.2,0,1,0,0,0,0,-.2,0,1,0,0,0])
MAX=np.array([88,139,88,139,50,50]*2+[88,50,50]+[25,25,25,25,25,5,5]*2)
def blend(s):
    s=np.clip(s,0.,1.)
    return s*s*(3.-2.*s)
def clip(x,lo,hi): return np.clip(x,lo,hi)
def quat(R): return Rotation.from_matrix(R).as_quat(scalar_first=True)

class Control:
    def __init__(self):
        self.r, self.ik=Robot(),Robot()
        self.qref=Q0.copy()
        self.initial=None
        self.step=0
        self.feet=np.array([[.027,.208,0],[.027,-.208,0]])
        self.integral=np.zeros(2)
        self.place_start=None
        self.open_start=None
        self.grounded_for=0.
        self.stable_for=0.
        self.box_velocity=np.zeros(3)
        self.box_spin=np.zeros(3)
        self.done=False
    def obs(self,s):
        self.t=t=s[0]
        self.p=p=s[1:4]
        self.R=Rotation.from_quat(s[4:8],scalar_first=True).as_matrix()
        self.q=q=s[8:37]
        self.v=v=s[43:72]
        self.dp=s[37:40]
        self.w=self.R@s[40:43]
        self.r.set(p,s[4:8],q,np.r_[s[37:43],v])
        self.cm,self.dcm=self.r.com()
        old_box=getattr(self,"box",s[79:82])
        old_rot=getattr(self,"boxR",None)
        self.box=s[79:82]
        self.box_velocity=.96*self.box_velocity+.04*(self.box-old_box)/DT
        self.boxR=Rotation.from_quat(s[82:86],scalar_first=True).as_matrix()
        if old_rot is not None:
            self.box_spin=.96*self.box_spin+.04*log(self.boxR@old_rot.T)/DT
        self.fkfeet=np.array([self.r.pose(n)[0] for n in ('lfoot','rfoot')])
        if self.initial is None:
            self.initial=s.copy()
            self.feet[:,:2]=self.fkfeet[:,:2]
            self.qref=q.copy()
        self.step=round(t/DT)
    def wbc(self,cmref,zref,Rref,weights,feet=None,arm_force=None,crefv=(0,0),crefa=(0,0),vz=0.):
        if feet is None: feet=self.feet
        r=self.r
        mass=r.mass
        if arm_force is not None: mass+=1
        self.integral=clip(self.integral+DT*(cmref-self.cm[:2]),-.075,.075)
        fxy=mass*(clip(19*(cmref-self.cm[:2])+8*(crefv-self.dcm[:2])+crefa+4*self.integral,-3,3))
        fz=mass*clip(9.81+42*(zref-self.p[2])+10*(vz-self.dp[2]),4.,15.)
        f=np.r_[fxy,fz]
        w=92*log(Rref@self.R.T)-12*self.w
        c=self.cm
        cop=np.array([c[0]-(c[2]*f[0]+w[1])/fz,c[1]+(w[0]-c[2]*f[1])/fz])
        # The sole can transmit moments only while the center of pressure stays inside it.
        if weights is None:
            left=clip((cop[1]-feet[1,1])/(feet[0,1]-feet[1,1]),0.01,.99)
            weights=np.array([left,1.-left])
        support=weights@feet[:,:2]
        offset=clip(cop-support,[-.081,-.033],[.086,.033])
        self.cop=support+offset
        u=r.d.qfrc_bias[6:35].copy()
        for i,name in enumerate(('lfoot','rfoot')):
            j,b=r.jac(name)
            inds=slice(6*i,6*i+6)
            anchor=np.r_[feet[i,:2]+offset,0.]
            F=weights[i]*f
            M=np.cross(anchor-self.fkfeet[i],F)+weights[i]*np.array([0,0,clip(w[2],-13,13)])
            u[inds]-=(j[:,6:35].T@F+b[:,6:35].T@M)[inds]
            err=self.qref[inds]-self.q[inds]
            stance=min(1.,weights[i]*9)
            if weights[i]>.999:
                stance=1.
                # The stance joints form a closed kinematic chain through the sole.
            k=(1-stance)*np.array([235,205,145,220,115,90])+stance*np.array([105,85,55,125,12,2])
            if weights[i]>.999: k=np.array([145,175,105,165,150,200])
            d=(1-stance)*np.array([8,7,5,8,4,3])+stance*np.array([6,5,3,6,2.2,2.2])
            if weights[i]>.999: d=np.array([9,10,6,9,7,8])
            u[inds]+=k*err-d*self.v[inds]
        k=np.array([155,135,180]+[74,72,55,65,21,23,23]*2)
        d=np.array([6,5,7]+[4,4,3,3.5,1.4,1.2,1.2]*2)
        u[12:]+=k*(self.qref[12:]-self.q[12:])-d*self.v[12:]
        if arm_force is not None:
            for name,F in zip(('lpalm','rpalm'),arm_force):
                j,_=r.jac(name)
                u[15:]+=j[:,21:35].T@F
        return clip(u,-MAX,MAX)
    def set_legs(self, pos, R, feet=None, swing=-1):
        if feet is None: feet=self.feet
        r=self.ik
        for i,name in enumerate(('lfoot','rfoot')):
            root,rootR=(self.p,self.R) if i==swing else (pos,R)
            r.set(root,quat(rootR),self.qref)
            j=slice(i*6,i*6+6)
            orient=rz((1-2*i)*.045)
            self.qref[j]=ik(r,name,slice(7+j.start,7+j.stop),slice(6+j.start,6+j.stop),feet[i],orient,wt=.36,iters=6)
    def set_hands(self,targets,ort):
        r=self.ik
        for i,name in enumerate(('lpalm','rpalm')):
            j=slice(15+i*7,22+i*7)
            r.set(self.p,quat(self.R),np.r_[self.q[:15],self.qref[15:]])
            self.qref[j]=ik(r,name,slice(7+j.start,7+j.stop),slice(6+j.start,6+j.stop),
                            targets[i],ort[i],wt=.15,iters=7,nom=Q0[j])
    def walking(self):
        t=self.t-12.
        cycle=2.71
        n=int((t+1e-8)/cycle)
        phase=t-n*cycle
        if self.step==6000:
            self.walk_cm0=self.cm.copy()
            self.walk_cmstart=np.array([.022,0.])
            self.walk_box0=self.box.copy()
            self.walk_angle0=log(self.boxR)[1]
            self.feet[:,:2]=self.fkfeet[:,:2]
            self.walk_feet=self.feet.copy()
            self.walk_feet[:,2]=.003
            self.last_step=-1
        stance=n%2
        swing=1-stance
        if n>=8:
            if self.last_step!=8:
                self.end_feet=self.fkfeet.copy()
                self.end_feet[:,2]=.002
                self.end_cmstart=self.cm[:2].copy()
                self.end_cmref=np.array([self.end_feet[:,0].mean()+.015,0.])
                self.last_step=8
            a=blend(phase/1.20)
            cc=(1-a)*self.end_cmstart+a*self.end_cmref
            return cc,np.zeros(2),.621,self.end_feet,None,-1,n,phase
        if n!=self.last_step:
            if n>0:
                self.walk_feet[stance,:2]=self.fkfeet[stance,:2]
                self.walk_cmstart=self.cm[:2].copy()
            self.walk_start=self.fkfeet[swing].copy()
            self.walk_start[2]=.003
            stride_target=.216*(n+1)+.01 if n<7 else 1.405
            self.walk_end=np.array([stride_target,(1-2*swing)*(.122 if n<7 else .113),.001])
            self.walk_goal=self.walk_feet[stance,:2].copy()
            self.landed=False
            self.last_step=n
        transfer=1.78
        swing_time=.78
        a=clip(phase/1.40,0,1)
        if phase<transfer:
            u=.018 if a<.72 else .035
            new=self.fkfeet[stance,:2]
            self.walk_feet[stance,:2]+=(new-self.walk_feet[stance,:2])*u
            self.walk_goal=self.walk_feet[stance,:2]+np.array([.004,-.014*(1-2*stance)])
        self.walk_goal[0]+=0.
        feet=self.walk_feet.copy()
        cmref=self.walk_cmstart+(self.walk_goal-self.walk_cmstart)*blend(a)
        cmvel=(self.walk_goal-self.walk_cmstart)*6*a*(1-a)/1.40
        b=clip((phase-transfer)/swing_time,0,1)
        feet[swing,0]=self.walk_start[0]+(self.walk_end[0]-self.walk_start[0])*blend((b-.10)/.73)
        feet[swing,1]=self.walk_start[1]+(self.walk_end[1]-self.walk_start[1])*blend(b/.80)
        feet[swing,2]=.003+.077*blend(b/.28)*blend((.94-b)/.33)-.006*blend((b-.74)/.26)
        zref=.705-.084*blend(t/1.3)
        if phase>=transfer and b>.81 and self.fkfeet[swing,2]<.014:
            self.landed=True
        if phase>=transfer and b<1. and not self.landed:
            w=np.zeros(2)
            w[stance]=1.
        else:
            w=None
            if phase<transfer:
                swing=-1
        return cmref,cmvel,zref,feet,w,swing,n,phase
    def put_down(self,targets,hand_pitch,yaw,grip,initial_z):
        if self.place_start is None:
            self.place_start=self.t
            self.put_feet=self.fkfeet.copy()
            self.put_feet[:,2]=.002
            self.put_z=initial_z
            self.put_cm0=self.cm[:2].copy()
            mid=self.put_feet[:,:2].mean(axis=0)
            self.put_cm=mid+.22*(self.put_feet[1,:2]-mid)
            self.put_cm[1]=mid[1] + .012
            self.put_cm[0]+=.009
            self.put_box0=self.box.copy()
            self.put_hands=np.asarray(targets).copy()
            self.put_pitch=hand_pitch
            self.put_yaw=yaw
            self.put_half=self.put_box0[2]-(np.abs(self.boxR[2])@HALF)
        age=self.t-self.place_start
        a=blend((age-.58)/3.95)
        b=blend((age-.04)/1.53)
        lift=0.
        opening=0.
        floor=float(np.abs(self.boxR[2])@HALF)
        bottom=self.box[2]-floor
        near_mark=np.linalg.norm(self.box[:2]-MARK)<=RADIUS-.01
        still=np.linalg.norm(self.box_velocity)<.045 and np.linalg.norm(self.box_spin)<.28
        if self.open_start is None:
            if age>2.6 and bottom<.009 and near_mark and still:
                self.grounded_for+=DT
            else:
                self.grounded_for=0.
            if self.grounded_for>.36:
                self.open_start=self.t
        if self.open_start is not None:
            elapsed=self.t-self.open_start
            opening=blend(elapsed/.85)
            lift=blend((elapsed-.78)/2.70)
            if elapsed>1.0 and bottom<.008 and near_mark and still:
                self.stable_for+=DT
            else:
                self.stable_for=0.
            if lift>=1. and self.stable_for>.75:
                self.done=True
        cmref=(1-b)*self.put_cm0+b*self.put_cm
        z=self.put_z+(.443-self.put_z)*a+.268*lift
        pitch=.550*a*(1-lift)
        self.qref[14]=.475*a*(1-lift)
        want_xy=(1-b)*self.put_box0[:2]+b*MARK
        want_z=self.put_box0[2]-a*(self.put_box0[2]-max(.122,floor-.041))
        want=np.r_[want_xy,want_z]
        error=clip(want-self.box,[-.08,-.09,-.07],[.08,.09,.065])
        shift=want-self.put_box0+.59*error
        if self.open_start is not None:
            if not hasattr(self,"release_shift"):
                self.release_shift=shift.copy()
            shift=self.release_shift.copy()
        turn=self.put_yaw
        hand_pitch=self.put_pitch + a*.12
        targets=self.put_hands+shift
        for i in range(2):
            targets[i]+=rz(turn)@np.array([-.10*lift,(1-2*i)*.118*opening,.32*lift])
        ort=[rz(turn)@ry(hand_pitch-.22*lift)]*2
        forces=np.array([rz(turn)@np.array([0,sign*grip*(1-opening),5*max(0.,1-a)*(1-opening)]) for sign in (-1,1)])
        return cmref,z,ry(pitch),targets,ort,forces,self.put_feet
    def compute(self,s):
        self.obs(s)
        t=self.t
        if self.step==0:
            self.starts=np.array([self.r.pose(n)[0] for n in ('lpalm','rpalm')])
            self.startR=[self.r.pose(n)[1] for n in ('lpalm','rpalm')]
            self.box0=self.box.copy()
        if self.step==400:
            self.feet[:,:2]=self.fkfeet[:,:2]
        squat=blend((t-1.0)/3.3)
        rise=blend((t-5.9)/4.9)
        rdot=6*clip((t-5.9)/4.9,0,1)*(1-clip((t-5.9)/4.9,0,1))/4.9
        sdot=6*clip((t-1.0)/3.3,0,1)*(1-clip((t-1.0)/3.3,0,1))/3.3
        down=squat-rise
        z=.760-.330*down-.055*rise
        cmref=np.array([.028+.013*down-.006*blend((t-5.3)/1.2),0.])
        R=ry(.595*down)
        self.qref[14]=.505*down
        closed=blend((t-4.4)/1.14)
        spread=.253-.105*closed
        reach=blend((t-1.05)/3.25)
        cmvel=np.zeros(2)
        feet=self.feet
        w=None
        swing=-1
        dx,dy=0.,0.
        if t>=12.:
            if self.place_start is None:
                cmref,cmvel,z,feet,w,swing,n,phase=self.walking()
                self.put_z0=z
            else:
                n,phase=8,0.
                z=self.put_z0
            dx,dy=self.cm[:2]-self.walk_cm0[:2]
            lean_scale=blend((phase-.45)/1.0)
            R=rx((-1+2*(n%2))*.028*lean_scale)
        targets=[]
        ort=[]
        hand_pitch=1.05+.23*rise
        yaw_adj=0.
        box_dx,box_dy,box_dz=0.,0.,0.
        grip=17*closed
        if t>=12.:
            bp=log(self.boxR)
            delta=self.box-self.walk_box0-np.array([dx,dy,0.])
            factor=blend((t-12.)/.65)
            box_dy=factor*clip(.92*delta[1],-.10,.10)
            box_dx=factor*clip(.46*delta[0],-.045,.045)
            box_dz=factor*clip(.56*delta[2],-.09,.04)
            hand_pitch-=factor*clip(.78*(bp[1]-self.walk_angle0),-.22,.40)
            yaw_adj=factor*clip(bp[2],-.38,.38)
            spread-=factor*.009
            grip+=factor*9.

        for i in range(2):
            sign=1-2*i
            target=self.box0+np.array([-.077-.112*blend((t-5.95)/4.85)+dx+box_dx,dy+box_dy,.104+.389*rise+box_dz])
            target+=rz(yaw_adj)@np.array([0,sign*spread,0])
            target=(1-reach)*self.starts[i]+reach*target
            targets.append(target)
            ort.append(self.startR[i] @ Rotation.from_rotvec(reach*log(self.startR[i].T@rz(yaw_adj)@ry(hand_pitch))).as_matrix())
        if self.step%5==0:
            self.set_legs(np.r_[self.p[:2]+.7*(cmref-self.cm[:2]),z],R,feet,swing)
            if t>1.05:
                self.set_hands(targets,ort)
        forces=np.array([rz(yaw_adj)@np.array([0,-grip,5*rise]),rz(yaw_adj)@np.array([0,grip,5*rise])]) if t>5.05 else None
        enter=((n>=8 or (n==7 and phase>=2.48)) and t>=33.42 and self.box[0]>=1.73 and abs(self.box[1])<.18 and self.box[2]>.25 and w is None) if t>=12. else False
        if self.place_start is not None or enter:
            cmref,z,R,targets,ort,forces,feet=self.put_down(targets,hand_pitch,yaw_adj,grip,z)
            w=None
            swing=-1
            cmvel=np.zeros(2)
            if self.step%5==0:
                self.set_legs(np.r_[self.p[:2]+.7*(cmref-self.cm[:2]),z],R,feet,swing)
                self.set_hands(targets,ort)
        u=self.wbc(cmref,z,R,w,feet,arm_force=forces,vz=.275*rdot-.330*sdot,crefv=cmvel)
        return u

def main():
    c=Control()
    for s in states():
        send(c.compute(s))
        if c.done or s[0]>=44.7:
            palms=[c.r.pose(name)[0].tolist() for name in ("lpalm","rpalm")]
            report={
                "placement_confirmed": c.done,
                "box_center_m": c.box.tolist(),
                "distance_to_mark_m": float(np.linalg.norm(c.box[:2]-MARK)),
                "box_speed_m_s": float(np.linalg.norm(c.box_velocity)),
                "box_angular_speed_rad_s": float(np.linalg.norm(c.box_spin)),
                "palm_centers_m": palms,
            }
            print(json.dumps(report),file=sys.stderr,flush=True)
            break
if __name__=='__main__': main()
