from pathlib import Path
import json,os,sys,subprocess as sp,traceback,time,socket
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z13-20261215'
mode=sys.argv[1]
t=sys.argv[2] if mode=='judge' else mode
assert t in ['a1', 'b1', 'c1', 'd1', 'a2', 'b2', 'c2', 'd2', 'a3', 'b3', 'c3', 'd3', 'a4', 'b4', 'c4', 'd4', 'a5', 'b5', 'c5', 'd5', 'x0', 'y0']
from g1_host import handle,judge
d=R/'logs'/t/sys.argv[2] if mode!='judge' else R/'eval'
def finish(ans):
 (d/'end').write_text(str(time.time()))
 (d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
if (t[0] in 'adx' or mode=='judge') and os.environ.get('OCE_NET_PRIVATE')!='1':
 p=sp.run(['bwrap','--unshare-user','--unshare-net','--ro-bind','/','/','--bind',str(R),str(R),'--proc','/proc','--dev','/dev','--tmpfs','/dev/shm','--tmpfs','/tmp','--',sys.executable,'-B',__file__,*sys.argv[1:]],env=dict(os.environ,OCE_NET_PRIVATE='1'))
 if p.returncode and mode!='judge' and not (d/'res').exists():finish(dict(error='isolated runtime unavailable'))
 sys.exit(p.returncode)
if (t[0] in 'adx' or mode=='judge'):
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
