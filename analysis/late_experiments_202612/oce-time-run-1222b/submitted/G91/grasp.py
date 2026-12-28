import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from model import make_model,Q0
from control import orientation_error

LEFT_MIN=np.array([-3.02,-1.54,-2.58,-1.04,-1.95,-1.61,-1.61])
LEFT_MAX=np.array([2.65,2.24,2.58,2.08,1.95,1.61,1.61])
MIRROR=np.array([1,-1,-1,1,-1,1,-1])
RIGHT_MIN=np.minimum(LEFT_MIN*MIRROR,LEFT_MAX*MIRROR)
RIGHT_MAX=np.maximum(LEFT_MIN*MIRROR,LEFT_MAX*MIRROR)
ARM_BOUNDS=[(LEFT_MIN,LEFT_MAX),(RIGHT_MIN,RIGHT_MAX)]

class Arms:
    def __init__(self,m):
        self.m=m
        self.d=mj.MjData(m)
        self.jp=np.zeros((3,35))
        self.jr=np.zeros((3,35))
        self.q=Q0[15:].reshape(2,7).copy()

    def solve(self,model_state,waist,centers,rots,loops=8):
        d=self.d
        d.qpos[:22]=model_state[:22]
        d.qpos[19:22]=waist
        for k in range(2):
            qs=slice(22+7*k,29+7*k)
            vs=slice(21+7*k,28+7*k)
            q=self.q[k]
            lower,upper=ARM_BOUNDS[k]
            for _ in range(loops):
                d.qpos[qs]=q
                mj.mj_kinematics(self.m,d)
                mj.mj_comPos(self.m,d)
                mj.mj_jacSite(self.m,d,self.jp,self.jr,k+2)
                rot=d.site_xmat[k+2].reshape(3,3)
                delta=centers[k]-d.site_xpos[k+2]
                angle=orientation_error(rots[k],rot)
                regular=np.array([1.,1.,1.,1.,1.3,.8,.8])
                J=np.vstack((self.jp[:,vs],self.jr[:,vs]*.16))
                rhs=np.r_[delta,angle*.16]
                dq=J.T@np.linalg.solve(J@J.T+np.eye(6)*.0014,rhs)
                residual=np.eye(7)-J.T@np.linalg.solve(J@J.T+np.eye(6)*.0014,J)
                comfort=np.array([-.45,.15 if k==0 else -.15,0,.55,0,0,0])
                dq+=.065*residual@(regular*(comfort-q))
                q=np.clip(q+np.clip(dq,-.24,.24),lower+.01,upper-.01)
            self.q[k]=q
        return self.q.ravel().copy()

def squat(m, feet, box, guess=None, palm_height=.064, min_height=.34, palm_pitch=.60):
    d=mj.MjData(m)
    # Symmetric stance for the squat planning pass.
    lo=np.r_[box[0]-.70,min_height,-.15,-.50,[-2.50,-.32,-.60,.1,-.86,-.25],LEFT_MIN]
    hi=np.r_[box[0]-.29,.59,.72,.51,[.45,.72,.60,2.84,.47,.25],LEFT_MAX]
    if guess is None:
        guess=np.r_[box[0]-.56,.43,.38,.49,[-1.9,.3,0,2.3,-.73,-.20],[-.1,.2,0,.25,0,0,0]]
    goal=box+np.array([-.035,.213,palm_height])
    R=Rotation.from_euler('y',palm_pitch).as_matrix()
    def f(v):
        x,z,pitch,waist=v[:4]
        d.qpos[:3]=[x,box[1],z]
        d.qpos[3:7]=Rotation.from_euler('y',pitch).as_quat(scalar_first=True)
        d.qpos[7:13]=v[4:10]
        d.qpos[13:19]=v[4:10]*[1,-1,-1,1,1,-1]
        d.qpos[19:22]=[0,0,waist]
        d.qpos[22:29]=v[10:]
        d.qpos[29:36]=v[10:]*MIRROR
        mj.mj_kinematics(m,d)
        mj.mj_comPos(m,d)
        foot=d.site_xpos[0]
        knee=d.xpos[5]
        return np.r_[
            25*(foot-feet[0]),
            4*orientation_error(np.eye(3),d.site_xmat[0].reshape(3,3)),
            25*(d.site_xpos[2]-goal),
            3*orientation_error(R,d.site_xmat[2].reshape(3,3)),
            14*(d.subtree_com[1,0]-feet[0,0]-.034),
            22*max(0,knee[0]-box[0]+.185),
            .18*(z-.46),.08*(pitch-.35),.08*(waist-.45),
            .07*v[10:],.15*max(0,-v[13]+.13)]
    sol=least_squares(f,np.clip(guess,lo+.001,hi-.001),bounds=(lo,hi),max_nfev=120)
    f(sol.x)
    return sol.x, d.qpos.copy(), d.site_xpos.copy(),d.subtree_com[1].copy(),sol.cost

