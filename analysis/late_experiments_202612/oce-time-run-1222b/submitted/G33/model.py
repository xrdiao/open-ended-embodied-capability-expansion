import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation

E = np.eye(3)
def rx(a): return Rotation.from_rotvec([a,0,0]).as_matrix()
def ry(a): return Rotation.from_rotvec([0,a,0]).as_matrix()
def rz(a): return Rotation.from_rotvec([0,0,a]).as_matrix()
def log(R): return Rotation.from_matrix(R).as_rotvec()
def strings(seq): return ' '.join(str(x) for x in seq)
def quat_y(a): return [np.cos(a/2),0,np.sin(a/2),0]
def quat_x(a): return [np.cos(a/2),np.sin(a/2),0,0]

def link(name,pos,axis,mass,com,quat=(1,0,0,0),inertia=None):
    if inertia is None: inertia = [mass*.005]*3
    return f'<body name="{name}" pos="{strings(pos)}" quat="{strings(quat)}"><inertial pos="{strings(com)}" mass="{mass}" diaginertia="{strings(inertia)}"/><joint name="{name}" axis="{strings(axis)}" armature="0.025" damping="0.05"/>'

def robot_xml(sim=False):
    c=['<mujoco><compiler angle="radian"/><option timestep="0.002"/><worldbody>']
    if sim: c+=['<geom type="plane" size="0 0 .1" friction="1 .005 .0001"/>']
    c+=['<body name="pelvis"><freejoint/><inertial pos="0 0 -.055" mass="3.813" diaginertia=".014 .012 .01"/>']
    for lr,sgn in [('l',1),('r',-1)]:
        c += [
         link(lr+'h0',[0,sgn*.064452,-.1027],E[1],1.35,[.002,sgn*.039,-.026]),
         link(lr+'h1',[0,sgn*.052,-.030465],E[0],1.52,[.028,.0,-.075],quat_y(-.174533)),
         link(lr+'h2',[.025001,0,-.12412],E[2],1.70,[-.052,0,-.094]),
         link(lr+'kn',[-.078273,sgn*.0021489,-.17734],E[1],1.93,[.006,0,-.122],quat_y(.174533)),
         link(lr+'a0',[0,-sgn*.000094445,-.30001],E[1],.074,[0,0,0]),
         link(lr+'a1',[0,0,-.017558],E[0],.62,[.024,0,-.015]),
         f'<site name="{lr}foot" pos=".025 0 -.031" size=".006"/>',
        ]
        if sim:
            c+=['<geom type="box" pos=".025 0 -.017" size=".085 .033 .014" friction="1 .005 .0001"/>']
        c+=['</body>'*6]
    c+= [
     link('waist0',[0,0,0],E[2],.214,[0,0,.02]),
     link('waist1',[-.0039635,0,.035],E[0],.085,[0,0,0]),
     link('waist2',[0,0,.019],E[1],10.0,[.002,0,.155],inertia=[.25,.20,.14])
    ]
    for lr,sgn in [('l',1),('r',-1)]:
        c+= [
         link(lr+'s0',[.0039563,sgn*.10022,.23778],E[1],.718,[0,sgn*.032,-.011],quat_x(sgn*.349066)),
         link(lr+'s1',[0,sgn*.038,-.013831],E[0],.643,[-.001,sgn*.007,-.064],quat_x(-sgn*.349066)),
         link(lr+'s2',[0,sgn*.00624,-.1032],E[2],.734,[.011,0,-.035]),
         link(lr+'e',[.01578,0,-.080518],E[1],.6,[.065,0,-.01]),
         link(lr+'w0',[.1,sgn*.00188791,-.01],E[0],.085,[.017,0,0]),
         link(lr+'w1',[.038,0,0],E[1],.133,[.022,0,0]),
         link(lr+'w2',[.046,0,0],E[2],.28,[.04,0,0]),
         f'<site name="{lr}palm" pos=".055 0 0" size=".006"/>',
        ]
        if sim:
            c+=['<geom type="box" pos=".055 0 0" size=".049 .013 .031" friction="1.4 .008 .0002"/>']
        c+=['</body>'*7]
    c+=['</body>'*4]
    if sim: c+=['<body name="box" pos=".45 0 .175"><freejoint/><geom type="box" size=".14 .18 .175" mass="1" friction=".7 .007 .0001"/></body>']
    c+=['</worldbody></mujoco>']
    return ''.join(c)

class Robot:
    def __init__(self, sim=False):
        self.m = mj.MjModel.from_xml_string(robot_xml(sim))
        self.d = mj.MjData(self.m)
        self.ep = {k:self.m.site(k).id for k in ['lfoot','rfoot','lpalm','rpalm']}
        self.mass = np.sum(self.m.body_mass[1:]) - float(sim)
        self.jp = np.zeros((3,self.m.nv))
        self.jr = np.zeros_like(self.jp)
        self.cmjac = np.zeros_like(self.jp)
    def set(self, pos, quat, q, v=None):
        self.d.qpos[:3] = pos
        self.d.qpos[3:7] = quat
        self.d.qpos[7:36] = q
        if v is not None: self.d.qvel[:35] = v
        mj.mj_forward(self.m,self.d)
    def pose(self,name):
        i = self.ep[name]
        return self.d.site_xpos[i].copy(),self.d.site_xmat[i].reshape(3,3).copy()
    def jac(self,name):
        mj.mj_jacSite(self.m,self.d,self.jp,self.jr,self.ep[name])
        return self.jp.copy(),self.jr.copy()
    def com(self):
        mj.mj_jacSubtreeCom(self.m,self.d,self.cmjac,1)
        return self.d.subtree_com[1].copy(),self.cmjac@self.d.qvel

LEG_BOUNDS = np.array([[-2.53,2.8],[-.52,2.95],[-2.75,2.75],[0,2.86],[-.872,.524],[-.26,.26]])
ARM_BOUNDS = np.array([[-3.08,2.67],[-1.58,2.24],[-2.61,2.61],[-1.04,2.09],[-1.97,1.97],[-1.61,1.61],[-1.61,1.61]])
def limits(name):
    A=(LEG_BOUNDS if name.endswith('foot') else ARM_BOUNDS).copy()
    if name.startswith('r'):
        A[1]=-A[1,::-1]
    return A

def ik(robot,name,qp,inds,target,orient,wt=.25,iters=12,nom=None):
    lim=limits(name)
    d=robot.d
    eye=np.eye(6)
    mj.mj_kinematics(robot.m,d)
    mj.mj_comPos(robot.m,d)
    def residual():
        p,R=robot.pose(name)
        return np.r_[target-p,wt*log(orient@R.T)]
    e=residual()
    for _ in range(iters):
        cost=e@e
        if cost<1e-8: break
        j,b=robot.jac(name)
        J=np.vstack((j[:,inds],wt*b[:,inds]))
        gram=J@J.T+eye*.00035
        dq=J.T@np.linalg.solve(gram,e)
        if nom is not None:
            dq += (np.eye(J.shape[1])-J.T@np.linalg.solve(gram,J)) @ (.07*(nom-d.qpos[qp]))
        dq*=min(1.,.22/max(np.linalg.norm(dq),1e-8))
        old=d.qpos[qp].copy()
        for rate in (1.,.5,.25,.1):
            d.qpos[qp]=np.clip(old+rate*dq,lim[:,0]+.001,lim[:,1]-.001)
            mj.mj_kinematics(robot.m,d)
            trial=residual()
            if trial@trial < cost:
                e=trial
                mj.mj_comPos(robot.m,d)
                break
        else:
            d.qpos[qp]=old
            mj.mj_kinematics(robot.m,d)
            mj.mj_comPos(robot.m,d)
            break
    return d.qpos[qp].copy()
