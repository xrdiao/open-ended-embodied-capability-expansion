"""Inserted before DDS registration in a separate instrumented replay."""
import copy, json, numpy as np
import g1_sim.plant as plantmod
from types import SimpleNamespace
switch=p.set_mode
snapshots=[]
times=[]
def capture(mode):
 if mode=='high' and p.mode=='low':
  q=copy.copy(p)
  q.d=copy.copy(p.d)
  for key in ('attitude','packet','velocity','requested','target','arm_cartesian','finger_commands'):
   setattr(q,key,copy.deepcopy(getattr(p,key)))
  del q.set_mode
  del q.low
  snapshots.append((q,len(audit.rows),time.monotonic()))
 return switch(mode)
p.set_mode=capture

def branches():
 folder=Path(sys.argv[1])
 result={'switch_count':len(snapshots)}
 if len(snapshots)==1:
  q,i,at=snapshots[0]
  ts=times[i-1:]
  ref=np.asarray(audit.rows[i:])
  assert len(ts)==len(ref) and ts
  result.update(index=i,sim_s=q.d.time,remaining_watchdog=q.deadline-at,initial_height=float(q.d.qpos[2]),steps=len(ts))
  traces={}
  for name in ['release','switch']:
   x=copy.copy(q)
   x.d=copy.copy(q.d)
   for key in ('attitude','packet','velocity','requested','target','arm_cartesian','finger_commands'):
    setattr(x,key,copy.deepcopy(getattr(q,key)))
   log=copy.copy(audit)
   log.rows=[];log.traces=[];log.commands=[];log.wall_ns=[]
   now=at
   plantmod.time=SimpleNamespace(monotonic=lambda:now)
   if name=='switch':assert x.set_mode('high')
   for now in ts:
    x.step();log.sample(x)
   traces[name]=np.asarray(log.rows)
  plantmod.time=time
  result['equal']=bool(np.array_equal(traces['switch'],ref))
  result['max_abs']=float(np.max(np.abs(traces['switch']-ref)))
  np.savez_compressed(folder/'fork.npz',**traces,wall_offsets=np.array(ts)-at)
 (folder/'fork.json').write_text(json.dumps(result,indent=2))
