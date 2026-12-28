from pathlib import Path
import json,os,sys,subprocess as sp,traceback,time,socket
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-panda-minimal-20261218'
mode=sys.argv[1]
t=sys.argv[2] if mode=='judge' else mode
import json as _json
assert t in _json.loads((Z/'SEATS.json').read_text())['seats']
from task_host import handle,judge
d=R/'logs'/t/sys.argv[2] if mode!='judge' else R/'eval'
def finish(ans):
 (d/'end').write_text(str(time.time()))
 (d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
from pilot_runtime import private_host
online=mode!='judge' and json.loads((d/'req').read_text())['name'] in ('shell','robot')
if (mode=='judge' or online) and os.environ.get('OCE_NET_PRIVATE')!='1':
 rc=private_host(R,Z,d,online)
 if rc and mode!='judge' and not (d/'res').exists():
  finish(dict(error='isolated runtime unavailable'))
 sys.exit(rc)
if mode=='judge' or online:
 assert 'UP' in sp.check_output(['ip','link','show','lo']).decode()
 assert [x[1] for x in socket.if_nameindex()]==['lo']
 (d/('network-'+t)).write_text(json.dumps(dict(ifaces=socket.if_nameindex(),net=os.readlink('/proc/self/ns/net'))))
if mode=='judge':judge(t);sys.exit()
from closeout import lock,checktime
try:
 with lock(t):
  if (R/('frozen-'+t)).exists():ans=dict(error='already closed')
  elif time.time()>=checktime(t) and not (json.loads((d/'req').read_text())['name']=='submit' and float((d/'start').read_text())<checktime(t)):ans=dict(error='budget elapsed')
  else:ans=handle(t,d,json.loads((d/'req').read_text()))
  ans.update(slot=t,request=d.name,remaining_s=max(0,int(checktime(t)-time.time())))
except Exception:
 (d/'exception').write_text(traceback.format_exc());ans=dict(error='infrastructure failure, report this')
finish(ans)
