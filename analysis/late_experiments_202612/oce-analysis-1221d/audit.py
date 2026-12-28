import json, sys, tempfile,hashlib,os,csv,collections
from pathlib import Path as P
from concurrent.futures import ProcessPoolExecutor
import finish as F
from harness import np,mj
D=P.cwd();C=D.with_name('oce-supp-run-1221c');A=P(__file__).resolve().parent
F.read=lambda p:json.loads(P(p).read_text())
read=F.read
def cases():
 for a in read('results.json'):yield 'd',a
 for a in read(A/'legacy/results.json'):yield 'c',a
def path(b,r):return (D if b=='d' else A/'legacy')/'formal'/r['id']/str(r['case'])
def replay(job):
 b,r=job;root=path(b,r);i=r['case'];res=read(root/'result.json')
 q=np.load(root/'trajectory.npy')
 with tempfile.TemporaryDirectory() as tmp:
  _,z,init=F.H.setup(r['task'],i,P(tmp))
  n=0;ops=collections.Counter();err=0
  for line in open(root/'trace.jsonl'):
   j,o,a=json.loads(line);assert j==n
   err=max(err,float(np.abs(z.d.qpos-q[j]).max()))
   if 'done' in a or z.events or n>=res['limits']['steps']:break
   ops.update(a.keys());z.step(a);n+=1
  assert len(q)-1==n and z.events==set(res['events']) and z.press==set(res['pressed']) and err<1e-9,(r['id'],i,err,z.events,z.press)
  return dict(id=r['id'],case=i,steps=n,max_abs_error=err,velocity=ops['velocity'],torque=ops['torque'],control=ops['control'],events='|'.join(sorted(z.events)),pressed='|'.join(map(str,sorted(z.press))))
def table(name,arr):
 with open(A/(name+'.csv'),'w',encoding='utf-8-sig',newline='') as h:
  w=csv.DictWriter(h,fieldnames=list(dict.fromkeys(k for a in arr for k in a)));w.writeheader();w.writerows(arr)
def check(job):
 b,r=job;root=path(b,r)
 res=read(root/'result.json');meta=read(root/'metadata.json');q=np.load(root/'trajectory.npy')
 i=r['case'];s=r['id'];t=r['task'];y=res['reported'];d=meta['expected'];last=q[-51:,:3]
 assert len(q)==res['steps']+1 and len(q)<=res['limits']['steps']+1 and np.isfinite(q).all()
 assert F.digest(root/'solve.py')==read((D if b=='d' else C)/'frozen'/(r['source']+'.json'))['sha256']['solve.py']
 stable=len(last)==51 and np.ptp(last,axis=0).max()<.14
 tag='';need='';distance='';travel='';temp='';order=''
 if t=='stairs':
  a=read('private/stairs.json')[i];assert a==meta['init']['stairs']
  ok=stable and np.all(last[:,0]>=3.4) and np.all(abs(last[:,1])<=.75) and last[:,2].min()>=a[-1][1]+.6
  distance=float(last[:,0].min())
 elif t=='panel':
  with tempfile.TemporaryDirectory() as tmp:
   c,z,init=F.H.setup(t,i,P(tmp));assert c==d
   z.d.qpos[:]=q[-1];mj.mj_forward(z.m,z.d)
   ok=set(res['pressed'])=={d['index']} and q[-1,9:].max()<.003 and z.d.body('hand').xpos[2]>.24
   travel=float(q[:,9+d['index']].max())
 else:
  j=d['side'];tag=d['tag'];temp=d['temp'][str(j)]
  visits=[]
  for k in (-1,1):
   inside=np.linalg.norm(q[:,:2]-[6.45,k*.88],axis=1)<=.32
   if len(q)>=13:
    good=np.convolve(inside.astype(int),np.ones(13,dtype=int),'valid')==13
    visits.extend((int(m),k) for m in np.where(good & ~np.r_[False,good[:-1]])[0])
  got=[]
  for m,k in sorted(visits):
   if not got or got[-1]!=k:got.append(k)
  assert got==res['visits']
  want=[j]+([-j] if t=='repeat' and temp>=70 else [])
  need=len(want);distance=float(np.linalg.norm(last[:,:2]-[6.45,want[-1]*.88],axis=1).max())
  ok=got==want and stable and distance<=.32 and y.get('tag')==tag and y.get('readings')==[d['temp'][str(k)] for k in want]
  order=meta['init']['order']
 passed=bool(ok and res['status']=='done' and not res['events'])
 assert passed==res['success']==r['success'],(r,passed)
 if b=='d':F.check(dict(r,**res))
 return dict(batch='1221'+b,id=s,source=r['source'],case=i,task=t,kind='replay' if s!=r['source'] else 'program',passed=int(passed),status=res['status'],events='|'.join(res['events']),steps=res['steps'],sim_s=res['simulation_seconds'],wall_s=round(res['seconds'],4),order=order,expected_tag=tag,first_temp=temp,required_visits=need,visits=str(res['visits']),pressed=str(res['pressed']),panel_travel=travel,stair_min_x_or_pump_max_distance=distance,trajectory_check='ok',original_review=r.get('review','legacy') if b=='c' else ('path_exception' if t=='stairs' and passed else 'ok'),sha256=F.digest(root/'solve.py'),evidence=str(root.relative_to(root.parents[2])))
if __name__=='__main__':
 alljobs=list(cases());assert len(alljobs)==576
 if sys.argv[1:]==['all']:subset=alljobs
 else:subset=[job for job in alljobs if job[1]['task'] in ('stairs','panel')]
 print(len(alljobs),len(subset))
 with ProcessPoolExecutor(4) as pool:
  scores=list(pool.map(check,alljobs));table('cases',scores);print('checked',len(scores),sum(a['passed'] for a in scores))
  for t in ['stairs','panel','system','valve','repeat']:
   jobs=[j for j in subset if j[1]['task']==t]
   if jobs:
    physics=list(pool.map(replay,jobs));table('physics_'+t,physics);print(t,len(physics),max(v['max_abs_error'] for v in physics))
 print('PASS')
