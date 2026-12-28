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
   p.step();audit.sample(p);dds.publish()
  when=max(when+.002,time.monotonic()-.05)
  time.sleep(max(0,when-time.monotonic()))
except Exception as e:
 err=repr(e);raise
finally:
 with dds.lock:
  audit.finish(p,err)
  p.d.ctrl[:]=0
