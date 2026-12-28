import os,math,json,sys
os.environ.update(MUJOCO_GL='osmesa',PYOPENGL_PLATFORM='osmesa',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',LP_NUM_THREADS='2')
from pathlib import Path
from collections import deque
import yaml,onnxruntime as ort,numpy as np,mujoco as mj
from PIL import Image
import xml.etree.ElementTree as ET
VELOCITY=Path('assets/velocity')
class G1:
    def __init__(self):
        cfg = yaml.safe_load((VELOCITY / "deploy.yaml").read_text())
        self.order = np.asarray(cfg["joint_ids_map"])
        self.home = np.asarray(cfg["default_joint_pos"])
        self.kp = np.asarray(cfg["stiffness"])
        self.kd = np.asarray(cfg["damping"])
        self.period = cfg["step_dt"]
        self.terms = cfg["observations"]
        self.scale = np.asarray(cfg["actions"]["JointPositionAction"]["scale"])
        self.offset = np.asarray(cfg["actions"]["JointPositionAction"]["offset"])
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.session = ort.InferenceSession(
            str(VELOCITY / "policy.onnx"), options, providers=["CPUExecutionProvider"]
        )
        self.input = self.session.get_inputs()[0].name
        self.reset()

    def to_dds(self, values):
        result = np.empty(len(self.order))
        result[self.order] = values
        return result

    def reset(self):
        self.history = {
            name: deque(maxlen=term["history_length"]) for name, term in self.terms.items()
        }
        self.action = np.zeros(len(self.order))

    def __call__(self, gyro, gravity, command, q, dq):
        samples = {
            "base_ang_vel": gyro,
            "projected_gravity": gravity,
            "velocity_commands": command,
            "joint_pos_rel": q[self.order] - self.home,
            "joint_vel_rel": dq[self.order],
            "last_action": self.action,
        }
        for name, history in self.history.items():
            sample = samples[name] * self.terms[name]["scale"]
            if not history:
                history.extend([sample] * history.maxlen)
            history.append(sample)
        obs = np.concatenate([item for history in self.history.values() for item in history])
        self.action = self.session.run(None, {self.input: obs[None].astype(np.float32)})[0][0]
        return self.to_dds(self.offset + self.scale * self.action)



NOMINAL=np.array([.1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5])
REST=np.tile([0.,.9,-1.8],4)
SRC_LIMIT=np.tile([23.7,23.7,45.43],4)
# Simulation-specific envelopes, not vendor speed specifications.
SPEED_LIMITS={-1:np.array([.35,.22,.45]),0:np.array([.55,.35,.65]),1:np.array([.65,.40,.75])}
class Go2:
    def __init__(self,path):
        o=ort.SessionOptions();o.intra_op_num_threads=1;o.inter_op_num_threads=1
        self.net=ort.InferenceSession(str(path),sess_options=o,providers=['CPUExecutionProvider'])
        assert self.net.get_inputs()[0].shape==[1,225]
        self.history=np.zeros((5,45),np.float32);self.action=np.zeros(12,np.float32)
    def reset(self):self.history.fill(0);self.action.fill(0)
    def target(self,q,dq,gravity,gyro,cmd):
        frame=np.r_[gyro*.25,gravity,cmd*np.array([2,2,.25]),q-NOMINAL,.05*dq,self.action]
        self.history[:-1]=self.history[1:];self.history[-1]=frame
        obs=np.concatenate([self.history[:,a:b].reshape(-1) for a,b in ((0,3),(3,6),(6,9),(9,21),(21,33),(33,45))])[None]
        self.action=self.net.run(['actions'],{'obs':obs.astype(np.float32)})[0][0]
        if not np.isfinite(self.action).all():raise RuntimeError('non-finite policy action')
        return NOMINAL+.25*self.action

def vec(x,n):
 if type(x)!=list or len(x)!=n or any(type(y) not in (int,float) or not math.isfinite(y) for y in x):raise ValueError('command')
 return np.array(x,float)
def fmt(a):return ' '.join(map(str,a))
class Device:
 def __init__(self,k,levels=None,buttons=None):
  self.k=k; self.t=0;self.events=set();self.press=set();self.limits=0
  src=Path('assets')/dict(go2='go2/robot.xml',g1='g1/g1_29dof.xml',panda='franka_emika_panda/panda.xml')[k]
  t=ET.parse(src).getroot();c=t.find('compiler');c.set('meshdir',str((src.parent/c.get('meshdir','')).resolve()))
  w=t.find('worldbody')
  ET.SubElement(w,'light',pos='0 -2 4',dir='0 .3 -1',directional='true')
  def box(name,p,s,col='.55 .61 .68 1'):
   ET.SubElement(w,'geom',type='box',name=name,pos=fmt(p),size=fmt(s),rgba=col)
  box('ground',[2,0,-.05],[9,4,.05])
  if k=='panda':
   self.buttons=buttons or [(.44,-.1),(.44,.1)]
   box('panel',[.44,0,.045],[.18,.24,.045])
   for i,(x,y) in enumerate(self.buttons):
    b=ET.SubElement(w,'body',name='key'+str(i),pos=fmt([x,y,.11]))
    ET.SubElement(b,'joint',name='travel'+str(i),type='slide',axis='0 0 -1',range='0 .012',damping='8',stiffness='480')
    ET.SubElement(b,'geom',type='cylinder',name='pad'+str(i),size='.022 .011',mass='.022',rgba='.92 .45 .1 1')
   z=t.find('keyframe/key');z.set('qpos',z.get('qpos')+' 0'*len(self.buttons))
  else:
   self.levels=levels if levels!=None else ([(1.5,.06),(1.91,.14),(2.36,.22),(2.82,.29)] if k=='g1' else [(1.65+.43*i,.105*(i+1)) for i in range(4)])
   for i,(x,h) in enumerate(self.levels):
    end=self.levels[i+1][0] if i+1<len(self.levels) else 9.
    box('step'+str(i),[(x+end)/2,0,h/2],[(end-x)/2,2,h/2],'.39 .46 .52 1' if i%2 else '.65 .7 .75 1')
   if k=='go2':
    box('divider',[6.575,0,.65],[1.425,.1,.65],'.86 .45 .18 1')
    for s in [-1,1]:
     box('rail'+str(s),[3.5,s*1.75,.65],[4.5,.05,.65])
     box('pump'+str(s),[7.17,s*.88,(self.levels[-1][1] if self.levels else 0)+.26],[.19,.28,.26],'.12 .5 .5 1')
  m=self.m=mj.MjModel.from_xml_string(ET.tostring(t,encoding='unicode'));m.opt.timestep=.002
  d=self.d=mj.MjData(m)
  if k!='g1':mj.mj_resetDataKeyframe(m,d,0)
  if k=='go2':
   self.policy=Go2('assets/go2_policy.onnx');d.qpos[2]=.34;d.qpos[7:]=NOMINAL
   for _ in range(300):
    d.ctrl[:]=np.clip(55*(NOMINAL-d.qpos[7:])-2*d.qvel[6:],-23.5,23.5);mj.mj_step(m,d)
  if k=='g1':
   p=self.policy=G1();self.a=m.jnt_qposadr[m.actuator_trnid[:,0]];self.b=m.jnt_dofadr[m.actuator_trnid[:,0]]
   d.qpos[self.a]=p.to_dds(p.home);mj.mj_forward(m,d)
   feet=[i for i in range(m.ngeom) if m.geom_type[i]==mj.mjtGeom.mjGEOM_SPHERE and m.geom_bodyid[i]>0]
   if feet:d.qpos[2]+=.002-min(d.geom_xpos[i,2]-m.geom_size[i,0] for i in feet)
  if k=='panda':mj.mj_step(m,d,nstep=250)
  mj.mj_forward(m,d)
 def state(self):
  d=self.d; a=dict(t=round(self.t*.02,4),q=d.qpos.tolist(),v=d.qvel.tolist())
  if self.k=='panda':
   a.update(q=a['q'][:9],v=a['v'][:9],hand=d.body('hand').xpos.tolist(),touch=sorted(self.press))
  return a
 def step(self,action):
  d,m,k=self.d,self.m,self.k
  if k=='panda':
   u=vec(action['control'],8)
   if np.any((u<m.actuator_ctrlrange[:,0])|(u>m.actuator_ctrlrange[:,1])):raise ValueError('range')
   d.ctrl[:]=u
  elif 'torque' in action:
   u=vec(action['torque'],m.nu)
   if np.any((u<m.actuator_ctrlrange[:,0])|(u>m.actuator_ctrlrange[:,1])):raise ValueError('range')
   d.ctrl[:]=u
  else:
   v=vec(action['velocity'],3)
   if max(abs(v))>1:raise ValueError('range')
   R=d.xmat[1].reshape(3,3);p=self.policy
   if k=='go2':target=np.clip(p.target(d.qpos[7:],d.qvel[6:],-R[2],d.qvel[3:6],v),m.jnt_range[1:,0]+.02,m.jnt_range[1:,1]-.02)
   else:target=p(d.sensor('imu_gyro').data,-R[2],v,d.qpos[self.a],d.qvel[self.b])
  for _ in range(10):
   if k!='panda' and 'torque' not in action:
    if k=='go2':tau=np.clip(20*(target-d.qpos[7:])-.5*d.qvel[6:],-SRC_LIMIT,SRC_LIMIT)+1.999*d.qvel[6:]
    else:tau=p.kp*(target-d.qpos[self.a])-p.kd*d.qvel[self.b]
    d.ctrl[:]=np.clip(tau,*m.actuator_ctrlrange.T)
   mj.mj_step(m,d)
   if not np.isfinite(d.qpos).all() or np.any(d.warning.number):raise RuntimeError('physics')
   if k!='panda' and (d.xmat[1,8]<.643 or abs(d.qpos[1])>1.95):self.events.add('fall_or_outside')
   for a,b in d.contact.geom:
    names=[m.geom(int(i)).name for i in (a,b)]
    if any(x.startswith(('rail','divider','pump')) for x in names):self.events.add('collision')
    if k=='g1' and any(x.startswith('step') or x=='ground' for x in names):
     if any(m.geom_bodyid[i]>0 and 'ankle' not in m.body(m.geom_bodyid[i]).name for i in (a,b)):self.events.add('nonfoot_contact')
    if k=='panda':
     robot_contact=any(1<int(m.geom_bodyid[i])<m.body('key0').id for i in (a,b))
     if robot_contact and ('panel' in names or 'ground' in names):self.events.add('collision')
     for name in names:
      if robot_contact and name.startswith('pad') and d.qpos[9+int(name[3:])]>.006:self.press.add(int(name[3:]))
  self.t+=1;mj.mj_forward(m,d)
  return self.state()
 def photo(self):
  cam=mj.MjvCamera();mj.mjv_defaultCamera(cam);cam.azimuth=117;cam.elevation=-24
  cam.distance=1.65 if self.k=='panda' else 4.4
  cam.lookat[:]=[.32,0,.35] if self.k=='panda' else [self.d.qpos[0]+.65,self.d.qpos[1],.55]
  with mj.Renderer(self.m,360,640) as r:
   r.update_scene(self.d,camera=cam);pic=r.render();assert pic.std()>8;return Image.fromarray(pic)
if __name__=='__main__':
 for k in sys.argv[1:]:
  z=Device(k); start=z.state();print(k,z.m.nu,z.m.nq,start['q'][:3],flush=True)
  for i in range(100):
   a={'control':[.08,0,0,-1.57079,0,1.57079,-.7853,230]} if k=='panda' else {'velocity':[.28 if i>=20 else 0,0,0]}
   r=z.step(a)
  print(k,r['q'][:3],z.events,r.get('hand'),flush=True);z.photo().save('checks/'+k+'.png')

