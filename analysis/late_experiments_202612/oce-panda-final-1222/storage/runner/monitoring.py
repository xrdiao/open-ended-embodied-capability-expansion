import numpy as np,json,mujoco as mj
class Safety:
 def __init__(self,e):
  m=e.m;self.r=e.record_dir
  assert m.opt.timestep==.002 and m.opt.cone==1 and m.opt.impratio==100 and m.na==1
  self.name=[m.body(int(i)).name or 'world' for i in m.geom_bodyid]
  self.arm=set(e.obs.arm);self.finger=set(e.obs.finger_bodies)
  self.props=set(e.obs.ids.values());self.moveable=self.props|{m.body('packing_box_lid').id}
  self.zids=sorted(self.props)
  self.floor=m.geom('floor').id
  self.g=m.geom_bodyid;self.limits=m.jnt_range[e.arm_joints].copy()
  self.path=(self.r/'physics.f64').open('wb');self.ct=(self.r/'contacts.f64').open('wb')
  self.width=1+m.nq+m.nv+m.nu+1+1+1
  self.streak=np.zeros(7,int);self.n=0;self.nct=0;self.issues={};self.pen=0;self.first=None;self.depth=0.;self.minf=1.;self.maxf=-1.;self.peak=0.;self.f=np.zeros(6)
  self.begin()
  (self.r/'schema.json').write_text(json.dumps(dict(width=self.width,nq=m.nq,nv=m.nv,fields=['time','qpos','qvel','ctrl','act','warning_count','retained_contacts'],contacts=['step','geom1','geom2','normal_N','distance_m','x','y','z'],retained='contacts involving the arm, fallen objects, and distances below -0.005',geoms=[m.geom(i).name for i in range(m.ngeom)],bodies=self.name,dt=.002,engine=mj.__version__)))
 def begin(self):
  self.buf=[]
 def sample(self,m,d):
  cs=[];deep=0.
  for j,c in enumerate(d.contact):
   a,b=int(c.geom1),int(c.geom2);i,k=self.g[a],self.g[b]
   deep=max(deep,-c.dist)
   if i not in self.arm and k not in self.arm and self.floor not in (a,b) and c.dist>=-.005:continue
   force=0.
   if c.efc_address>=0:
    mj.mj_contactForce(m,d,j,self.f);force=float(self.f[0])
   cs.append((a,b,force,c.dist,*c.pos))
  row=np.concatenate(([d.time],d.qpos,d.qvel,d.ctrl,d.act,[d.warning.number.sum(),len(cs)]))
  self.buf.append((row,cs,float(d.xpos[self.zids,2].min()),deep))
 def issue(self,key,info):
  if key not in self.issues:self.issues[key]=dict(step=self.n,t=self.n*.002,detail=info)
 def commit(self):
  assert len(self.buf)==25
  for row,cs,z,dep in self.buf:
   self.n+=1
   assert abs(self.n*.002-row[0])<1e-5
   self.path.write(row.tobytes())
   if not np.isfinite(row).all():self.issue('nonfinite',self.n)
   if row[-2]:self.issue('sim_warning',int(row[-2]))
   dif=np.maximum(self.limits[:,0]-row[1:8],row[1:8]-self.limits[:,1])
   self.streak=(self.streak+1)*(dif>np.deg2rad(1))
   if dif.max()>np.deg2rad(5) or self.streak.max()>=50:self.issue('arm_limit',dif.tolist())
   fingers=row[8:10];self.minf=min(self.minf,*fingers);self.maxf=max(self.maxf,*fingers)
   if min(fingers)<-.005 or max(fingers)>.045:self.issue('finger_limit',fingers.tolist())
   if z<-.02:self.issue('dropped_below_table',z)
   self.depth=max(self.depth,dep)
   for a,b,F,dist,*p in cs:
    self.nct+=1;self.ct.write(np.array([self.n,a,b,F,dist,*p],dtype='<f8').tobytes())
    i,k=self.g[a],self.g[b];detail=[self.name[a],self.name[b],F,dist]
    if dist<-.005:
     self.pen+=1
     if self.first is None:self.first=[self.n,detail]
    if F<=1.e-4:continue
    if i not in self.arm and k in self.arm:i,k=k,i
    if i in self.arm:
     self.peak=max(self.peak,F)
     if k in self.arm:
      if {i,k}!=self.finger:self.issue('self_contact',detail)
     elif k in self.moveable:
      if i not in self.finger:self.issue('nonfinger_object',detail)
     else:self.issue('robot_fixture',detail)
    elif self.floor in (a,b) and (i in self.props or k in self.props):self.issue('object_floor',detail)
  self.begin()
 def finish(self,e):
  self.path.close();self.ct.close()
  assert self.n==e.steps*25
  out=dict(steps=self.n,sim_s=self.n*.002,contacts=self.nct,safe=not self.issues if self.n else None,issues=self.issues,penetration_contacts=self.pen,peak_mm=self.depth*1000,first_penetration=self.first,finger_mm=[self.minf*1000,self.maxf*1000] if self.n else None,arm_contact_peak_N=self.peak)
  (self.r/'safety.json').write_text(json.dumps(out,indent=2))

