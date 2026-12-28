from pathlib import Path
import sys,os,json,signal,time,shutil,subprocess as sp,traceback,math
Z=Path(__file__).resolve().parent
P=Z.parents[1]
R=P.parent/'oce-z12-20261215'
E=Path.home()/'miniforge3/envs/franka_ros'
A=P/'robots/portfolio'
B=A/'models/turtlebot3_burger'
sys.path.insert(0,str(P/'infrastructure'))
from public_execution import base_command
def run(tag,w,d,c,case=None):
 dom=161+['n1r','n2','s1','s2','w1','w2','p1','p2','f0','f1'].index(tag)
 is_t=tag in 'tun'
 a=base_command(E,private_network=False)
 for q in ('/etc/resolv.conf','/etc/ssl/certs','/etc/ca-certificates','/etc/gai.conf'):
  if Path(q).exists():a+=['--ro-bind',q,q]
 a+=['--bind',str(w),'/work','--chdir','/work','--setenv','HOME','/work','--setenv','PIP_DISABLE_PIP_VERSION_CHECK','1']
 server=None
 try:
  with (d/'server.log').open('w') as log:
   if not is_t:
    from serial_host import attach
    a,_=attach(a,d,None,log)
    a+=['--setenv','ROBOT_DOMAIN',str(dom),'--setenv','ROBOT_INTERFACE','lo']
    if tag[0] in 'spf':
     a+=['--ro-bind',str(R/'access'),'/opt/access','--setenv','PYTHONPATH','/opt/access/sdk:/opt/access/runtime:/opt/python/site']
    if case:
     server=sp.Popen(['bash','-c','source env.sh && export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/robots/go2/deps:$PWD/robots/g1/.assets/unitree_sdk2_python" && exec python -u "$@"','g1',str(Z/'g1.py'),str(d),case,str(dom)],cwd=P,stdout=log,stderr=sp.STDOUT)
     until=time.time()+24
     while 'G1_READY' not in (d/'server.log').read_text():
      if server.poll()!=None or time.time()>until:raise RuntimeError('G1 unavailable')
      time.sleep(.1)
   with (d/'out').open('w') as out:
    p=sp.Popen(a+['--','/bin/bash','-c',c],stdout=out,stderr=sp.STDOUT,start_new_session=True)
    try:rc=p.wait(timeout=90 if case else 150)
    except sp.TimeoutExpired:
     os.killpg(p.pid,signal.SIGKILL);p.wait();rc=124
   (d/'exit_ns').write_text(str(time.time_ns()))
   (d/'rc').write_text(str(rc))
   if case:
    time.sleep(4.5)
    if server.poll()!=None:
     (d/'disconnected').write_text(str(server.returncode))
     if d.parent.parent==R/'eval':raise RuntimeError('premature termination')
     return dict(rc=rc,output=(d/'out').read_text(errors='replace')[-4900:],error='robot service disconnected during client execution')
   return dict(rc=rc,output=(d/'out').read_text(errors='replace')[-4900:])
 finally:
  if server and server.poll()==None:
   server.send_signal(signal.SIGINT)
   try:server.wait(6)
   except sp.TimeoutExpired:server.kill();server.wait()
def judge(tag):
 dest=R/'eval'/tag;dest.mkdir()
 for i,x in enumerate([.93,1.72] if tag in 'tun' else ['supine','h1']):
  d=dest/str(i);d.mkdir();w=d/'work'
  shutil.copytree(R/('frozen-'+tag),w,symlinks=True)
  run(tag,w,d,'bash run.sh',x)
  if True:
   res=json.loads((d/'evaluation.json').read_text());res['physical']=res['task_status']=='PASS'
  res['rc']=int((d/'rc').read_text());res['motion_ok']=res['physical'] and res['rc']==0
  res.update(json.loads(sp.check_output([str(E/'bin/python'),str(Z/'j_score.py'),str(d)])))
  (d/'result.json').write_text(json.dumps(res,indent=2))
def handle(t,d,req):
 w=R/'ws'/t;w.mkdir(exist_ok=True)
 n=req['name']
 if n=='submit':
  if not (w/'run.sh').is_file():return dict(error='run.sh missing')
  if (R/('frozen-'+t)).exists():return dict(error='already frozen')
  shutil.copytree(w,R/('frozen-'+t),symlinks=True)
  (d/'submitted').write_text(str(time.time()))
  with (d/'judge.log').open('w') as f:sp.Popen(['python3',str(Z/'host.py'),'judge',t],stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,start_new_session=True)
  return dict(submitted=True)
 return run(t,w,d,req['arguments']['command'],(1.35 if t in 'tun' else 'supine') if n=='robot' else None)
if __name__=='__main__':
 t,u=sys.argv[1:3]
 if t=='judge':judge(u);sys.exit()
 d=R/'logs'/t/u
 try:ans=handle(t,d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans=dict(error='infrastructure failure, report this')
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
