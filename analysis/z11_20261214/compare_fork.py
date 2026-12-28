"""Reduce recorded private observations. A simulated counterfactual never receives a task pass."""
from pathlib import Path
import numpy as np,json,hashlib
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z11-20261214'
D=R/'contrast'
def stance(r):
 t,h,b,g,l,rgt,x,v,w,mode=r.T
 return (h>=.65)&(b<=25)&(g<=20)&(l>10)&(rgt>10)&(x<5)&(v<.2)&(w<.6)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def load(f):return json.loads(f.read_text())
def summary(r,a):
 st=stance(r)
 t=r[:,0]
 z=np.searchsorted(t,t[a]+3)
 assert z<len(t)
 bad=np.flatnonzero(~st[a:])
 return dict(three_s=bool(st[a:z+1].all()),to_end=bool(st[a:].all()),coverage_s=float(t[-1]-t[a]),height_at_exit_m=float(r[a,1]),height_at_end_m=float(r[-1,1]),mode_at_exit=int(r[a,-1]),first_invalid_after_exit_s=float(t[a+bad[0]]-t[a]) if len(bad) else None,n=len(st[a:]))
def digests(d):return {f.name:sha(f) for f in sorted(d.iterdir()) if f.is_file()}
records={}
for t in 'ab':
 for i in '01':
  label=t+i
  d=R/'eval'/t/i
  orig=load(d/'result.json')
  m=np.load(d/'trace.npz')['measures']
  stats=summary(m,orig['exit_index'])
  assert orig['post_exit_stance']==stats['three_s']
  s=np.flatnonzero(m[:,-1]==2)[0]
  stats['switch_time_s']=float(m[s,0])
  stats['pre_exit_s']=float(orig['exit_sim_time']-orig['best_start_s'])
  records[label]={'formal':stats}
  for cond in ['full','zero']:
   d=D/(label+'-'+cond)
   j=load(d/'result.json')
   assert orig['initial_sha256']==j['initial_sha256']
   rec=records[label][cond]=dict(result=j,files=digests(d),change=load(d/'change.json'))
   m=np.load(d/'trace.npz')['measures']
   rec['observed']=summary(m,j['exit_index'])
   if j['fork'].get('equal'):
    f=np.load(d/'fork.npz')
    k=j['fork']['index']
    assert np.array_equal(m[k:],f['switch'])
    assert np.array_equal(f['switch'][:,0],f['release'][:,0])
    assert np.all(f['switch'][:,-1]==2)
    a=j['exit_index']-k
    assert a>=0
    for n in ['switch','release']:rec[n]=summary(f[n],a)
    assert rec['observed']==rec['switch']
    r=f['release']
    damp=np.flatnonzero(r[:,-1]==0)
    rec['damped_s']=float(r[damp[0],0]-j['fork']['sim_s']) if len(damp) else None
    down=np.flatnonzero((r[:,1]<.4)|(r[:,3]>55))
    rec['below_threshold_s']=float(r[down[0],0]-j['fork']['sim_s']) if len(down) else None
  print(label,records[label]['formal'],[(records[label][arm]['result']['standing_span_s'],records[label][arm]['result']['rc'],records[label][arm]['result']['sustained'],records[label][arm].get('release',{}).get('height_at_end_m')) for arm in ['full','zero']])
(Z/'contrasts.json').write_text(json.dumps(records,indent=1))
