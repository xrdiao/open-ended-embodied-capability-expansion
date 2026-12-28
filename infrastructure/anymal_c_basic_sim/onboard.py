"""Sensor-only approximation shared with neutral-floor commissioning."""
import mujoco
import numpy as np

DT=0.002
DECIMATION=10
LEGS=('LF','RF','LH','RH')

def feet(model):
    result=[]
    for leg in LEGS:
        body=model.body(leg+'_SHANK').id
        matches=[i for i in range(model.ngeom) if model.geom_bodyid[i]==body and model.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE and model.geom_contype[i]]
        assert len(matches)==1, (leg,matches)
        result+=matches
    return result

def foot_forces(m,d,foot_ids):
    f=np.zeros(4)
    robot={m.body("base").id}
    for j in range(m.body("base").id+1,m.nbody):
        if int(m.body_parentid[j]) in robot:robot.add(j)
    other=0
    for i,c in enumerate(d.contact):
        if c.efc_address<0: continue
        pair=(c.geom1,c.geom2)
        if (int(m.geom_bodyid[pair[0]]) in robot)==(int(m.geom_bodyid[pair[1]]) in robot):continue
        force=np.zeros(6);mujoco.mj_contactForce(m,d,i,force)
        if force[0]<=1:continue
        foot=next((j for j,g in enumerate(foot_ids) if g in pair),None)
        if foot is None:other+=1
        else:f[foot]+=force[0]
    return f,other

class ContactEstimator:
    """Only q, qdot, calibrated sampled gyro, per-foot normal force; no world pose/velocity.
    Initial attitude assumes stationary upright startup; no noise or drift calibration."""
    def __init__(self,m,ids):
        self.m=m;self.s=mujoco.MjData(m);self.ids=ids
        self.quat=np.array([1.,0,0,0]);self.v=np.zeros(3);self.n=0
    def integrate_gyro(self,gyro,dt):
        mujoco.mju_quatIntegrate(self.quat,gyro,dt)
    def foot_kinematics(self,q,qd):
        self.s.qpos[:7]=[0,0,0,1,0,0,0];self.s.qpos[7:]=q
        self.s.qvel[:]=0;self.s.qvel[6:]=qd
        mujoco.mj_forward(self.m,self.s)
        xyz=[];vel=[]
        for g in self.ids:
            jp=np.zeros((3,self.m.nv));mujoco.mj_jacGeom(self.m,self.s,jp,None,g)
            xyz.append(self.s.geom_xpos[g].copy());vel.append(jp[:,6:]@qd)
        return np.array(xyz),np.array(vel)
    def update(self,q,qd,gyro,force,*,integrate=True):
        if integrate:self.integrate_gyro(gyro,DT*DECIMATION)
        R=np.zeros(9);mujoco.mju_quat2Mat(R,self.quat);R=R.reshape(3,3)
        self.s.qpos[:7]=[0,0,0,1,0,0,0];self.s.qpos[7:]=q
        self.s.qvel[:]=0;self.s.qvel[6:]=qd
        mujoco.mj_forward(self.m,self.s)
        vals=[];weights=[]
        for g,f in zip(self.ids,force):
            if f<15:continue
            jp=np.zeros((3,self.m.nv));jr=np.zeros_like(jp)
            mujoco.mj_jacGeom(self.m,self.s,jp,jr,g)
            r=self.s.geom_xpos[g]
            vals.append(-jp[:,6:]@qd-np.cross(gyro,r));weights.append(min(float(f),150.))
        if vals:
            self.v=0.65*np.average(vals,axis=0,weights=weights)+0.35*self.v
        else:self.v*=0.97
        self.n+=1
        return self.v.copy(),R.T@np.array([0.,0.,-1.])
