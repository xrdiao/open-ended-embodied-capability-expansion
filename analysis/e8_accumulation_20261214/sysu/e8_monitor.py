"""Private sampling only. Segmentation is reconstructed offline."""
import time, numpy as np,mujoco as mj
class Monitor:
    def __init__(self,m,cfg,dest):
        self.m,self.cfg,self.dest=m,cfg,dest
        self.g=cfg['robot']=='g1'
        self.j=np.array([m.actuator_trnid[i,0] for i in range(m.nu)])
        self.rows=[];self.frames=[];self.tip=cfg['task']==7
        base=m.body('pelvis' if self.g else 'base').id
        self.base=base
        links={base}
        for b in range(base+1,m.nbody):
            if m.body_parentid[b] in links:links.add(b)
        self.bw=float(sum(m.body_mass[b] for b in links)*9.81)
        self.robot=set(i for i in range(m.ngeom) if m.geom_bodyid[i] in links)
        self.feet=set(i for i in self.robot if (m.body(m.geom_bodyid[i]).name.endswith('ankle_roll_link') if self.g else m.geom(i).name in ('FL','FR','RL','RR')))
        self.ground=m.geom('floor').id
        if self.tip:
            self.hands={m.geom(s+'_contact_hand').id for s in ('left','right')}
            self.key=m.geom('key').id
        self.force=np.zeros(6)
    def sample(self,d):
        m=self.m
        loads=non=depth=stroke=0.;hand=False;other=False
        for i,c in enumerate(d.contact):
            a,b=map(int,c.geom)
            if a not in self.robot and b not in self.robot:continue
            if self.ground in (a,b):
                mj.mj_contactForce(m,d,i,self.force)
                n=max(0.,float(self.force[0]))/self.bw
                loads+=n
                if a not in self.feet and b not in self.feet:non+=n
            else:
                depth=max(depth,-1000*c.dist)
                if self.tip and self.key in (a,b):
                    if self.hands.intersection((a,b)):hand=True
                    else:other=True
        if self.tip:stroke=float(d.joint('stroke').qpos[0])
        mat=d.xmat[self.base]
        tilt=np.degrees(np.arccos(np.clip(mat[8],-1,1)))
        torso=np.degrees(np.arccos(np.clip(d.body('torso_link').xmat[8],-1,1))) if self.g else tilt
        q=d.qpos[m.jnt_qposadr[self.j]]
        exceed=np.degrees(np.maximum(0,np.maximum(m.jnt_range[self.j,0]-q,q-m.jnt_range[self.j,1])))
        self.rows.append([d.time,time.time(),*d.qpos[:3],np.arctan2(mat[3],mat[0]),tilt,torso,np.linalg.norm(d.qvel[:3]),np.linalg.norm(d.qvel[3:6]),loads,non,depth,stroke,hand,other,*exceed])
        if len(self.rows)%10==0 and self.cfg['task'] in (2,8):self.frames.append(np.r_[d.time,d.qpos,d.mocap_pos.flatten(),d.mocap_quat.flatten()])
    def close(self):
        np.savez_compressed(self.dest/'monitor.npz',rows=np.asarray(self.rows),frames=np.asarray(self.frames),names=[self.m.joint(j).name for j in self.j],BW=self.bw)
