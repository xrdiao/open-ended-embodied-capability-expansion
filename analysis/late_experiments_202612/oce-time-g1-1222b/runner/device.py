"""Trusted evaluator: a torque vector is the only accepted actuation."""
from gateway import *
import mujoco as mj,numpy as np,sys,signal,os,select
CELL=ROOT/'private'/os.environ.get('QA_CELL','cell')
HOME=[-.2,.15,0,.4,-.2,0,-.2,-.15,0,.4,-.2,0,0,0,0,0,.2,0,1,0,0,0,0,-.2,0,1,0,0,0]
def make(task,label):
 m=mj.MjModel.from_xml_path(str(CELL/(task+'.xml')))
 assert m.nu==29 and m.opt.timestep==.002
 d=mj.MjData(m);d.qpos[:7]=[0,0,.80,1,0,0,0];d.qpos[7:36]=HOME
 x,y,deg=json.loads((CELL/'cases.json').read_text())[label][task];a=np.deg2rad(deg)/2
 if task=='box':
  d.qpos[36:39]=[.45+x,y,.175];d.qpos[39:43]=[np.cos(a),0,0,np.sin(a)]
 else:
  d.qpos[3:7]=[np.cos(a),0,0,np.sin(a)];d.qvel[:2]=[x,y]
 mj.mj_forward(m,d);return m,d
def run(task,label,work,out,seconds,entry='run.py'):
 out.mkdir(parents=True)
 m,d=make(task,label);k=m.nq
 assert task in ('dance','box') and len(HOME)==29
 n=int(seconds*500);x=np.zeros((n+1,m.nq+m.nv+30));x[0,:1+m.nq+m.nv]=np.r_[0,d.qpos,d.qvel]
 limits=m.jnt_actfrcrange[1:30,1];assert np.all(limits>0)
 contacts=[];f=np.zeros(6);obs=np.zeros(86);goal=np.array([1.85,0.,0.]);t=time.time()
 # [t, qpos robot 36, qvel robot 35, pelvis imu 7, box pose 7]; goal in public input.
 header=dict(task=task,label=label,seconds=seconds,start=t,body=digest((CELL/'dance.xml').read_bytes()),scene=digest((CELL/(task+'.xml')).read_bytes()),entry=entry)
 (out/'open.json').write_text(json.dumps(header))
 with (out/'console.log').open('wb') as log:
  p=sp.Popen(isolated(work)+['python','-Bu',entry],stdin=sp.PIPE,stdout=sp.PIPE,stderr=log,bufsize=0)
  why='complete';i=0
  try:
   for i in range(n):
    obs[0]=d.time;obs[1:37]=d.qpos[:36];obs[37:72]=d.qvel[:35];obs[72:79]=d.sensordata[87:94]
    if task=='box':obs[79:]=d.qpos[36:43]
    p.stdin.write(obs.tobytes())
    if not select.select([p.stdout],[],[],25 if not i else 5)[0]:raise TimeoutError
    b=p.stdout.read(232)
    if not b:why='client_exit';break
    a=np.frombuffer(b,'<f8')
    if a.shape!=(29,) or not np.all(np.isfinite(a)):raise ValueError('command')
    d.ctrl[:]=np.clip(a,-limits,limits);mj.mj_step(m,d)
    row=x[i+1];row[0]=d.time;row[1:k+1]=d.qpos;row[1+k:-29]=d.qvel;row[-29:]=d.ctrl
    for j,c in enumerate(d.contact):
     if c.efc_address<0:continue
     mj.mj_contactForce(m,d,j,f)
     contacts.append([i,*c.geom,c.dist,f[0],*c.pos])
    if d.warning.number.sum():raise RuntimeError('physics warning')
    if d.qpos[2]<.23:why='down';break
   else:i=n
  except Exception as e:why=repr(e)
  finally:
   p.stdin.close()
   try:p.wait(timeout=3)
   except sp.TimeoutExpired:p.kill();p.wait()
 stop=int(np.argmax(x[:,0]));x=x[:stop+1]
 np.savez_compressed(out/'trace.npz',state=x,contact=np.array(contacts).reshape(-1,8))
 info=dict(end=time.time(),rc=p.returncode,reason=why,steps=stop,warnings=int(d.warning.number.sum()),seconds=d.time)
 (out/'close.json').write_text(json.dumps(info))
 print(task,label,why,p.returncode,round(d.time,3),'pelvis',d.qpos[:3].round(3),'min',round(x[:,3].min(),3),'box',d.qpos[36:].round(3),'wall',round(time.time()-t,1))
if __name__=='__main__':
 task,batch,work,seconds,*cases=sys.argv[1:]
 for label in cases:run(task,label,P(work),ROOT/'qa'/batch/label,float(seconds))
