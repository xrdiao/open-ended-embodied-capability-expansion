from pathlib import Path
import json,os,sys,subprocess as sp,traceback,time,socket
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z12-20261215'
mode=sys.argv[1]
t=sys.argv[2] if mode=='judge' else mode
assert t in [x+y for x in 'nswpcd' for y in '12']+['n1r']+['f0','f1','c0']
if t[0] in 'cd':from serial import handle,judge
else:from g1_host import handle,judge
d=R/'logs'/t/sys.argv[2] if mode!='judge' else R/'eval'
def finish(ans):
 (d/'end').write_text(str(time.time()))
 (d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
if t[0] in 'nscf' and os.environ.get('OCE_NET_PRIVATE')!='1':
 p=sp.run(['bwrap','--unshare-user','--unshare-net','--ro-bind','/','/','--bind',str(R),str(R),'--proc','/proc','--dev','/dev','--tmpfs','/dev/shm','--tmpfs','/tmp','--',sys.executable,'-B',__file__,*sys.argv[1:]],env=dict(os.environ,OCE_NET_PRIVATE='1'))
 if p.returncode and mode!='judge' and not (d/'res').exists():finish(dict(error='isolated runtime unavailable'))
 sys.exit(p.returncode)
if t[0] in 'nscf':
 assert 'UP' in sp.check_output(['ip','link','show','lo']).decode()
 assert [x[1] for x in socket.if_nameindex()]==['lo']
 (d/('network-'+t)).write_text(json.dumps(dict(ifaces=socket.if_nameindex(),net=os.readlink('/proc/self/ns/net'))))
if mode=='judge':judge(t);sys.exit()
try:ans=handle(t,d,json.loads((d/'req').read_text()))
except Exception:
 (d/'exception').write_text(traceback.format_exc());ans=dict(error='infrastructure failure, report this')
finish(ans)
