from pathlib import Path
import sys,os,json,signal,time,shutil,subprocess as sp,traceback,math
Z=Path(__file__).resolve().parent
P=Z.parents[1]
R=P.parent/'oce-z11-20261214'
E=Path.home()/'miniforge3/envs/franka_ros'
A=P/'robots/portfolio'
B=A/'models/turtlebot3_burger'
sys.path.insert(0,str(P/'infrastructure'))
from public_execution import base_command
def run(tag,w,d,c,case=None):
 dom={'a':197,'b':198}[tag]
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
    if case:
     server=sp.Popen(['bash','-c','source env.sh && export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/robots/go2/deps:$PWD/robots/g1/.assets/unitree_sdk2_python" && exec python -u "$@"','g1',str(Z/'g1_fork.py'),str(d),case,str(dom)],cwd=P,stdout=log,stderr=sp.STDOUT)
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
   try:server.wait(35)
   except sp.TimeoutExpired:server.kill();server.wait()
