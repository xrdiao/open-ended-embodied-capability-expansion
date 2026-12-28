from pathlib import Path
import time,sys,signal
Z=Path(__file__).resolve().parent
P=Z.parents[1]
sys.path[:0]=[str(P/'infrastructure'),str(P/'robots/g1'),str(Z.parent/'e7_evolution_20261214/sysu')]
from g1_sim.plant import Plant
from g1_sim.dds import DdsBridge,initialize
from recovery import place,Recovery
end=False
def stop(*a):
 global end
 end=True
p=place(Plant(),sys.argv[2])
audit=Recovery(p,Path(sys.argv[1]),sys.argv[2])
low=p.low
def observe(packet):
 accepted=low(packet)
 if accepted:audit.packets+=1
 return accepted
p.low=observe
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

initialize(int(sys.argv[3]))
dds=DdsBridge(p)
signal.signal(signal.SIGINT,stop)
signal.signal(signal.SIGTERM,stop)
err=None
print('G1_READY',flush=True)
when=time.monotonic()
try:
 while not end and p.d.time<120:
  with dds.lock:
   times.append(time.monotonic());p.step();audit.sample(p);dds.publish()
  when=max(when+.002,time.monotonic()-.05)
  time.sleep(max(0,when-time.monotonic()))
except Exception as e:
 err=repr(e);raise
finally:
 with dds.lock:
  audit.finish(p,err)
  p.d.ctrl[:]=0
  branches()
