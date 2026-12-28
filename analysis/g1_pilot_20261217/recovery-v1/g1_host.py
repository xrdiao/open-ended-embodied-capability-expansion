from pathlib import Path
import sys,os,json,signal,time,shutil,subprocess as sp,traceback,math
Z=Path(__file__).resolve().parent
P=Z.parents[2]
R=P.parent/'oce-g1-pilot-20261217'/'recovery-v1'
SOURCE=Z.parents[1]/'z13_20261215'
from pilot_runtime import add_runtime, proxy_environment, verify_reset
E=Path.home()/'miniforge3/envs/franka_ros'
A=P/'robots/portfolio'
B=A/'models/turtlebot3_burger'
sys.path.insert(0,str(P/'infrastructure'))
from public_execution import base_command
def run(tag,w,d,c,case=None):
 dom={'a1-1-r1': 207, 'a2-1': 200, 'a1-2': 201, 'a2-2': 202, 'a0-2': 203, 'a2-3': 204, 'a0-3': 205, 'a1-3': 206, 'preflight': 208}[tag]
 is_t=False
 a=base_command(E,private_network=False)
 a+=proxy_environment()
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
    a=add_runtime(a,R)
    if case:
     server=sp.Popen(['bash','-c','source env.sh && export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/robots/go2/deps:$PWD/robots/g1/.assets/unitree_sdk2_python" && exec python -u "$@"','g1',str(SOURCE/'g1.py'),str(d),case,str(dom)],cwd=P,stdout=log,stderr=sp.STDOUT)
     until=time.time()+24
     while 'G1_READY' not in (d/'server.log').read_text():
      if server.poll()!=None or time.time()>until:raise RuntimeError('G1 unavailable')
      time.sleep(.1)
     verify_reset(d,case)
     if tag=="preflight" and d.name in ("fault-probe","fault-probe-v2"):
      server.kill();server.wait()
   with (d/'out').open('w') as out:
    limit=90 if case else 150
    if d.parent.parent==R/'logs':
     limit=min(limit,float((d.parent/'deadline').read_text())-time.time()-0.15)
    if limit<=0:return dict(rc=124,error='budget elapsed')
    p=sp.Popen(a+['--','/bin/bash','-c',c],stdout=out,stderr=sp.STDOUT,start_new_session=True)
    try:rc=p.wait(timeout=limit)
    except sp.TimeoutExpired:
     os.killpg(p.pid,signal.SIGKILL);p.wait();rc=124
   (d/'exit_ns').write_text(str(time.time_ns()))
   (d/'rc').write_text(str(rc))
   if case:
    time.sleep(4.5)
    if server.poll()!=None:
     (d/'disconnected').write_text(str(server.returncode))
     if d.is_relative_to(R/'eval'):raise RuntimeError('premature termination')
     return dict(rc=rc,output=(d/'out').read_text(errors='replace')[-4900:],error='robot service disconnected during client execution',service_exit_code=server.returncode)
   reply=dict(rc=rc,output=(d/'out').read_text(errors='replace')[-4900:])
   if rc==124:reply.update(error='client timed out',timed_out=True)
   return reply
 finally:
  if server and server.poll()==None:
   server.send_signal(signal.SIGINT)
   try:server.wait(6)
   except sp.TimeoutExpired:server.kill();server.wait()
  if case and (d/'trace.npz').is_file():
   verify_reset(d,case,frame=True)
def judge(tag, d, x):
 if True:
  w=d/'work'
  shutil.copytree(R/('frozen-'+tag),w,symlinks=True)
  run(tag,w,d,'bash run.sh',x)
  if True:
   res=json.loads((d/'evaluation.json').read_text());res['physical']=res['task_status']=='PASS'
  res['rc']=int((d/'rc').read_text());res['motion_ok']=res['physical'] and res['rc']==0
  res.update(json.loads(sp.check_output([str(E/'bin/python'),str(SOURCE/'j_score.py'),str(d)])))
  (d/'result.json').write_text(json.dumps(res,indent=2))
def handle(t,d,req):
 from closeout import freeze
 w=R/'ws'/t;w.mkdir(exist_ok=True)
 if req['name']=='submit':return freeze(t,'manual',d)
 return run(t,w,d,req['arguments']['command'],'supine' if req['name']=='robot' else None)
