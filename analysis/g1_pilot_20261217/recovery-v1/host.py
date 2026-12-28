from pathlib import Path
import json,os,sys,subprocess as sp,traceback,time,socket
Z=Path(__file__).resolve().parent
R=Z.parents[3]/'oce-g1-pilot-20261217'/'recovery-v1'
mode=sys.argv[1]
t=sys.argv[2] if mode=='judge' else mode
assert t in ['a1-1-r1', 'a2-1', 'a1-2', 'a2-2', 'a0-2', 'a2-3', 'a0-3', 'a1-3', 'preflight']
from g1_host import handle,judge
d=R/'logs'/t/sys.argv[2] if mode!='judge' else R/'eval'/t/sys.argv[3]
def finish(ans):
 (d/'end').write_text(str(time.time()))
 (d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
from pilot_runtime import private_host
online=mode!='judge' and json.loads((d/'req').read_text())['name'] in ('shell','robot')
if (mode=='judge' or online) and os.environ.get('OCE_NET_PRIVATE')!='1':
 try:rc=private_host(R,Z,d,online)
 except Exception:
  (d/'outer_exception').write_text(traceback.format_exc());rc=125
 if rc and mode!='judge' and not (d/'res').exists():
  finish(dict(error='isolated device runtime failed; instance exited',runtime_exit_code=rc,slot=t,request=d.name,remaining_s=max(0,int(checktime(t)-time.time()))))
 sys.exit(rc)
if mode=='judge' or online:
 assert 'UP' in sp.check_output(['ip','link','show','lo']).decode()
 assert [x[1] for x in socket.if_nameindex()]==['lo']
 (d/('network-'+t)).write_text(json.dumps(dict(ifaces=socket.if_nameindex(),net=os.readlink('/proc/self/ns/net'))))
if mode=='judge':judge(t,d,sys.argv[4]);sys.exit()
from closeout import lock,checktime
try:
 with lock(t):
  if (R/('frozen-'+t)).exists():ans=dict(error='already closed')
  elif time.time()>=checktime(t) and not (json.loads((d/'req').read_text())['name']=='submit' and float((d/'start').read_text())<checktime(t)):ans=dict(error='budget elapsed')
  else:ans=handle(t,d,json.loads((d/'req').read_text()))
  ans.update(slot=t,request=d.name,remaining_s=max(0,int(checktime(t)-time.time())))
except Exception:
 (d/'exception').write_text(traceback.format_exc())
 service_log=d/'server.log'
 ans=dict(error='device execution failed; instance exited',service_output=service_log.read_text(errors='replace')[-2000:] if service_log.exists() else '',slot=t,request=d.name,remaining_s=max(0,int(checktime(t)-time.time())))
finish(ans)
