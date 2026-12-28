from pathlib import Path
import subprocess as sp,json,time
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z12-20261215'
for t,u,cmd in [('f0','probe',"""python3 - <<'S'
import socket,os,time
print(socket.if_nameindex())
import unitree_sdk2py.core.channel as c
c.ChannelConfigHasInterface=c.ChannelConfigHasInterface.replace('multicast="default"', 'multicast="true"')
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
c.ChannelFactoryInitialize(int(os.environ['ROBOT_DOMAIN']),'lo')
q=c.ChannelSubscriber('rt/lowstate',LowState_)
q.Init()
x=q.Read(4.0)
assert x is not None
print('LIVE',x.tick)
S"""),('c0','pty','ls /dev/ttyUSB0; python3 -c "import socket;print(socket.if_nameindex())"')]:
 d=R/'logs'/t/(u+str(time.time_ns()));d.mkdir(parents=True)
 (d/'req').write_text(json.dumps(dict(name='robot',arguments=dict(command=cmd))))
 sp.run(['python3','-B',str(Z/'host.py'),t,d.name])
 print(t,(d/'res').read_text()[:450],flush=True)
