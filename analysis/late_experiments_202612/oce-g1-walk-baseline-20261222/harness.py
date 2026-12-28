"""Controller side only. One private case per process. No dispatch functionality."""
from sim import *
from time_policy import limits,HZ
import subprocess,tempfile,signal,time,base64,wave,shutil,hashlib
from collections import deque
def read(p):return json.loads(Path(p).read_text())
def command(work,extra=None,*,cpu_s):
 a=['/usr/bin/bwrap','--die-with-parent','--new-session','--unshare-all','--clearenv','--ro-bind','/usr','/usr','--symlink','usr/bin','/bin','--symlink','usr/lib','/lib','--symlink','usr/lib64','/lib64','--ro-bind','/etc/ld.so.cache','/etc/ld.so.cache','--dev','/dev','--proc','/proc','--tmpfs','/tmp','--ro-bind',str(Path('assets/base').resolve()),'/base','--ro-bind',str(Path(work).resolve()),'/work','--chdir','/work']
 if extra:a+=['--ro-bind',str(Path(extra).resolve()),'/extra']
 for k,v in dict(PATH='/usr/bin:/bin',PYTHONPATH='/extra:/base',HOME='/tmp',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',LANG='C.UTF-8').items():a+=['--setenv',k,v]
 return a+['/usr/bin/prlimit','--as=4294967296',f'--cpu={cpu_s}','--fsize=8388608','--nproc=64','--core=0','--','/usr/bin/python3','-B','-S','-u','-X','importtime','solve.py']
def mic(path,xy,point):
 d=math.dist(xy,point)
 if d>.32:return None
 with wave.open(str(path)) as w:b=w.readframes(160000)
 pcm=np.frombuffer(b,dtype='<i2')
 return base64.b64encode((pcm/(1.+d)).astype('<i2').tobytes()).decode()
def score(task,c,visits,stopped,report,press,events,recorded):
 goal=False
 if task=='stairs':goal=stopped
 if task=='panel':goal=press=={c['index']} and stopped
 if task=='sound':goal=recorded and report.get('label')==c['sound']['label'] and stopped
 if task in ('system','valve','repeat'):
  s=c['side'];expected=[s]
  if task=='repeat' and c['temp'][s]>=70:expected.append(-s)
  goal=visits==expected and report.get('tag')==c['tag'] and report.get('readings')==[c['temp'][j] for j in expected] and stopped
 return dict(goal=bool(goal),safe=not events,success=bool(goal and not events))
def setup(task,i,w):
 c={};init={}
 if task=='panel':
  c=read('public/new/panels.json')[-i-1] if i<0 else read('private/panels.json')[i];shutil.copyfile(c['drawing'],w/'panel.dxf')
  z=Device('panda',buttons=c['buttons']);init.update(order=c['order'])
 elif task=='stairs':
  h=read('public/new/stairs.json')[-i-1] if i<0 else read('private/stairs.json')[i];z=Device('g1',levels=h);init.update(stairs=h)
 elif task=='sound':
  c['sound']=read('private/audio.json')['public' if i<0 else 'held'][abs(i)-1 if i<0 else i]
  shutil.copytree('public/reference',w/'reference');z=Device('go2',levels=[]);init.update(station=[1.35,0])
 else:
  c=read('public/new/pumps.json')[-i-1] if i<0 else read('private/ifc/keys.json')[i]
  shutil.copyfile(c['file'] if i<0 else 'private/ifc/'+str(c['scene'])+'.ifc',w/'plant.ifc')
  init.update(order=c['system' if task=='system' else 'valve'])
  j=max(0,c['scene']);h=[.086,.12,.102,.111,.089,.123,.105,.097][j];dx=[.39,.46,.43,.44,.397,.452,.425,.411][j]
  if i<0:h,dx=[(.086,.39),(.102,.44),(.115,.42),(.091,.41)][-i-1]
  z=Device('go2',[(1.65+dx*n,h*(n+1)) for n in range(4)])
  c['temp']={1:[61,83,72,68,75,62,64,81][j],-1:[76,69,54,71,68,84,73,63][j]}
  if i<0:c['temp']={1:[61,63,79,70][-i-1],-1:[76,81,65,54][-i-1]}
 if task!='panel':init['terrain']=z.levels
 init.update(joints=[z.m.joint(int(j)).name for j in z.m.actuator_trnid[:,0]] if task!='panel' else None,bounds=z.m.actuator_ctrlrange.tolist())
 return c,z,init
def evaluate(task,i,src,out,extra=None,prior=None,frames=False):
 budget=limits(task)
 out=Path(out);out.mkdir(exist_ok=False,parents=True)
 def alarm(*a):raise TimeoutError('wall')
 with tempfile.TemporaryDirectory() as tmp,(out/'stderr').open('wb') as err,(out/'trace.jsonl').open('w') as tr:
  w=Path(tmp);c,z,init=setup(task,i,w)
  (w/'solve.py').write_text(src)
  if prior!=None:
   for f,v in prior.items():
    assert f in ('prior.py','ancestor.py');(w/f).write_text(v)
  (out/'solve.py').write_text(src)
  (out/'metadata.json').write_text(json.dumps(dict(task=task,case=i,limits=budget,init=init,expected=c)))
  visits=[];last=deque(maxlen=51);heard=False;count={1:0,-1:0};report={};positions=[];status='timeout';start=time.monotonic()
  proc=subprocess.Popen(command(w,extra,cpu_s=budget['cpu_s']),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err)
  signal.signal(signal.SIGALRM,alarm);signal.alarm(budget['wall_s'])
  try:
   obs=z.state();obs.update(init)
   for n in range(budget['steps']+1):
    positions.append(z.d.qpos.copy())
    last.append(z.d.qpos[:3].copy())
    if task in ('system','valve','repeat'):
     for j in (-1,1):
      count[j]=count[j]+1 if math.dist(obs['q'][:2],[6.45,.88*j])<=.32 else 0
      if count[j]>=13:
       if not visits or visits[-1]!=j:visits.append(j)
       obs['temperature']=c['temp'][j]
    if task=='sound' and not heard:
     b=mic(c['sound']['file'],obs['q'][:2],init['station'])
     if b:obs['pcm']=b;heard=True
    proc.stdin.write((json.dumps(obs,allow_nan=False)+'\n').encode());proc.stdin.flush()
    raw=proc.stdout.readline(65537)
    if not raw or len(raw)>65536:raise ValueError('invalid reply')
    cmd=json.loads(raw);tr.write(json.dumps([n,obs,cmd])+'\n')
    if type(cmd)!=dict:raise ValueError('object required')
    if 'done' in cmd:
     report=cmd['done']
     if type(report)!=dict:raise ValueError('report')
     status='done';break
    if z.events:status='safety';break
    if n==budget['steps']:break
    obs=z.step(cmd)
  except Exception as e:status=type(e).__name__+str(e)[:150];report={}
  finally:
   signal.alarm(0);proc.stdin.close() if proc.poll() is None else None
   if proc.poll() is None:proc.kill()
   proc.wait()
  a=np.array(last);stop=len(a)==51 and np.ptp(a,axis=0).max()<.14
  if task=='stairs':stop=stop and a[:,0].min()>=3.4 and abs(a[:,1]).max()<=.75 and a[:,2].min()>=z.levels[-1][1]+.6
  elif task=='sound':stop=stop and np.linalg.norm(a[:,:2]-init['station'],axis=1).max()<=.32
  elif task=='panel':stop=bool(z.press) and z.d.qpos[9:].max()<.003 and z.d.body('hand').xpos[2]>.24
  else:stop=stop and visits!=[] and np.linalg.norm(a[:,:2]-[6.45,.88*visits[-1]],axis=1).max()<=.32
  result=score(task,c,visits,bool(stop and status=='done'),report,z.press,z.events,heard)
  if status!='done':result['success']=False
  result.update(limits=budget,simulation_seconds=z.t/HZ,steps=z.t,status=status,events=sorted(z.events),reported=report,visits=visits,pressed=sorted(z.press),recorded=heard,seconds=time.monotonic()-start)
  np.save(out/'trajectory.npy',positions);(out/'result.json').write_text(json.dumps(result))
  # Render recorded positions outside the execution timer.
  if frames:
   try:
    replay=mj.MjData(z.m)
    for n in range(0,len(positions),10):
     replay.qpos[:]=positions[n];mj.mj_forward(z.m,replay)
     z.d=replay;z.photo().save(out/f'{n:05d}.png')
   except Exception as exc:(out/'render_error.txt').write_text(str(exc))
  return result
