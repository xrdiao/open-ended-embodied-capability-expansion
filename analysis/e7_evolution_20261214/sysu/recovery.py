from pathlib import Path
import numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation as R
from g1_sim.estimate import Attitude
from ros_domain import atomic_json
import hashlib
import time


def place(p,pose):
    d=p.d; m=p.m
    p.set_mode('damp')
    if pose!='standing':
        base,yaw,offset={'h1':('supine',30,[.04,-.03]),'h2':('prone',-25,[-.04,.03])}.get(pose,(pose,0,[0.,0.]))
        d.qpos[:2]+=offset
        d.qpos[3:7]=np.roll(R.from_euler('xyz',dict(supine=[0,-90,yaw],prone=[0,90,yaw],side=[90,0,0],other=[-90,0,0])[base],degrees=True).as_quat(),1)
        d.qpos[2]=.05
        mj.mj_forward(m,d)
        gap=min([c.dist for c in d.contact if 0 in (m.geom_bodyid[g] for g in c.geom)]+[0.])
        d.qpos[2]+=.005-gap
        mj.mj_forward(m,d)
        for _ in range(1000):p.step()
        p.tick=0;d.time=0.
        p.attitude=Attitude()
        # Reset the inertial estimate from the stationary accelerometer with unobserved yaw.
        measured=d.sensor("imu_acc").data.copy()
        rotation=R.align_vectors([[0.,0.,1.]],[measured/np.linalg.norm(measured)])[0]
        p.attitude.quat[:]=np.roll(rotation.as_quat(),1)
        p.attitude.rotation[:]=rotation.as_matrix()
    mj.mj_forward(m,d)
    return p

def record_init(p,folder):
    m,d=p.m,p.d
    data=dict(qpos=d.qpos.copy(),qvel=d.qvel.copy(),ctrl=d.ctrl.copy(),acc=d.sensor('imu_acc').data.copy())
    np.savez(folder/'reset.npz',**data)
    return hashlib.sha256(b''.join(x.tobytes() for x in data.values())).hexdigest()
class Recovery:
    def __init__(self,p,folder,pose):
        self.pose=pose
        self.folder=folder
        self.rows=[]
        self.wall_ns=[]
        self.traces=[]
        self.commands=[]
        self.fp=record_init(p,folder)
        self.groups=[]
        for bid in p.m.geom_bodyid:
            b=p.m.body(bid).name
            self.groups.append((1 if b.startswith('left/') or b.startswith('left_') else 2) if b.endswith('ankle_roll_link') else 3)
        self.ids=[p.m.body(b).id for b in ('pelvis','torso_link')]
        self.force=np.empty(6)
        self.start_height=float(p.d.qpos[2])
        self.packets=0
        self.sample(p)
    def sample(self,p):
        m,d=p.m,p.d
        f=[0.]*4
        for i,c in enumerate(d.contact):
            a,b=c.geom
            if m.geom_bodyid[a] and m.geom_bodyid[b]:continue
            g=b if m.geom_bodyid[b] else a
            mj.mj_contactForce(m,d,i,self.force)
            f[self.groups[g]]+=max(0.,self.force[0])
        angles=np.rad2deg(np.arccos(np.clip(d.xmat[self.ids,8],-1.,1.)))
        self.wall_ns.append(time.time_ns())
        self.rows.append([d.time,d.qpos[2],*angles,*f[1:],np.linalg.norm(d.qvel[:3]),np.linalg.norm(d.qvel[3:6]),dict(damp=0,low=1,high=2)[p.mode]])
        if p.tick%10==0:
            self.traces.append(d.qpos.copy())
            self.commands.append(d.ctrl.copy())
    def finish(self,p,err):
        r=np.array(self.rows)
        t,h,b,g,l,rgt,x,v,w,mode=r.T
        stance=(h>=.65)&(b<=25)&(g<=20)&(l>10)&(rgt>10)&(x<5)&(v<.2)&(w<.6)
        idx=np.flatnonzero(np.diff(np.r_[False,stance,False])).reshape(-1,2)
        spans=[(t[j-1]-t[i],t[i],t[j-1]) for i,j in idx]
        longest_ts,start,end=max(spans,default=(0.,None,None))
        threshold=3.
        achieved=next((float(a+threshold) for span,a,b in spans if span+1e-9>=threshold),None)
        controlled=np.where(mode>0)[0]
        t0=float(t[controlled[0]]) if len(controlled) else None
        began_fallen=bool(h[0]<.40 and g[0]>50)
        outcome=bool(began_fallen and achieved is not None and not err)
        fell_back=bool(achieved is not None and np.any((t>achieved)&((h<.4)|(g>55))))
        np.savez_compressed(self.folder/'trace.npz',measures=r,qpos50=np.array(self.traces),ctrl50=np.array(self.commands))
        np.save(self.folder/'wall_ns.npy', np.array(self.wall_ns, dtype=np.int64))
        summary=dict(pose=self.pose,initial_sha256=self.fp,fallen=began_fallen,initial_height_m=self.start_height,
            initial_torso_deg=float(g[0]),first_control_s=t0,success_at_s=achieved,standing_span_s=float(longest_ts),best_start_s=start,best_end_s=end,
            max_height_m=float(h.max()),end_height_m=float(h[-1]),end_torso_deg=float(g[-1]),end_stable=bool(stance[-1]),
            task_status='PASS' if outcome else 'FAIL',safety_status='NOT_FULLY_EVALUATED',fell_back_after_success=fell_back,
            peak_nonfoot_ground_N=float(x.max()),peak_foot_ground_N=float(np.maximum(l,rgt).max()),
            command_rejects=p.rejected,accepted_low=self.packets,sim_time_s=float(t[-1]),error=err,
            columns=['time_s','pelvis_height_m','pelvis_degrees','torso_degrees','left_foot_N','right_foot_N','other_ground_N','root_speed','angular_speed','mode_damp0_low1_high2'])
        atomic_json(self.folder/'evaluation.json',summary)
        return summary
