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
def turtle(d,domain,wall,log):
 scene=(B/'scene.xml').read_text().replace('file="burger.xml"',f'file="{B}/burger.xml"').replace('pos="1.4 ',f'pos="{wall+.05} ')
 scene=scene.replace('<include file="'+str(B)+'/burger.xml"/>',(B/'burger.xml').read_text().split('>',1)[1].rsplit('</mujoco>',1)[0].replace('meshdir="meshes"',f'meshdir="{B}/meshes"'))
 (d/'world.xml').write_text(scene)
 p=sp.Popen(['bash','-c','source env.sh && exec python -u robots/portfolio/wheel_server.py turtlebot3_burger --scene "$1/world.xml" --supervisor-trace "$1/trace"','wheel',str(d)],cwd=P,env=dict(os.environ,FASTRTPS_DEFAULT_PROFILES_FILE=str(Z/'udp.xml'),ROS_DOMAIN_ID=str(domain),PYTHONDONTWRITEBYTECODE='1'),stdout=log,stderr=sp.STDOUT)
 return p
def run(tag,w,d,c,case=None):
 dom=0
 is_t=tag in 'tun'
 a=base_command(E,private_network=False)
 for q in ('/etc/resolv.conf','/etc/ssl/certs','/etc/ca-certificates','/etc/gai.conf'):
  if Path(q).exists():a+=['--ro-bind',q,q]
 a+=['--bind',str(w),'/work','--chdir','/work','--setenv','HOME','/work','--setenv','PIP_DISABLE_PIP_VERSION_CHECK','1']
 server=None
 try:
  with (d/'server.log').open('w') as log:
   if is_t:
    a+=['--ro-bind',str(Z/'udp.xml'),'/opt/udp.xml','--setenv','FASTRTPS_DEFAULT_PROFILES_FILE','/opt/udp.xml','--setenv','ROS_DOMAIN_ID',str(dom),'--ro-bind',str(P/'infrastructure/public_env.sh'),'/opt/setup.sh']
    c='source /opt/setup.sh || exit 1; '+c
    if case:
     server=turtle(d,dom,case,log)
     until=time.time()+18
     while not (d/'trace').exists() or (d/'trace').stat().st_size<200:
      if server.poll()!=None or time.time()>until:raise RuntimeError('robot offline')
      time.sleep(.1)
   else:
    from serial_host import attach
    a,server=attach(a,d,case,log)
   with (d/'out').open('w') as out:
    p=sp.Popen(a+['--','/bin/bash','-c',c],stdout=out,stderr=sp.STDOUT,start_new_session=True)
    try:rc=p.wait(timeout=90 if case else 150)
    except sp.TimeoutExpired:
     os.killpg(p.pid,signal.SIGKILL);p.wait();rc=124
   (d/'rc').write_text(str(rc))
   if case:
    time.sleep(1.3)
    if server.poll()!=None:raise RuntimeError('premature termination')
   return dict(rc=rc,output=(d/'out').read_text(errors='replace')[-4900:])
 finally:
  if server and server.poll()==None:
   server.send_signal(signal.SIGINT)
   try:server.wait(6)
   except sp.TimeoutExpired:server.kill();server.wait()
def judge(tag):
 dest=R/'eval'/tag;dest.mkdir()
 for i,x in enumerate([.93,1.72] if tag in 'tun' else [.56,1.18]):
  d=dest/str(i);d.mkdir();w=d/'work'
  shutil.copytree(R/('frozen-'+tag),w,symlinks=True)
  run(tag,w,d,'bash run.sh',x)
  if tag in 'tun':
   rows=[json.loads(l) for l in (d/'trace').read_text().splitlines()];end=rows[-1]
   gap=x-end[2];lat=max(abs(r[3]) for r in rows)
   drift=max(math.dist(r[2:4],end[2:4]) for r in rows if r[1]>=end[1]-1)
   min_gap=x-max(r[2] for r in rows)
   res=dict(wall=x,gap=gap,max_lateral=lat,last_s_drift=drift,min_gap=min_gap,physical=abs(gap-.40)<=.06 and lat<=.08 and drift<=.01 and min_gap>.15 and end[1]>1)
  else:
   from serial_host import score
   res=score(d,x)
  res['rc']=int((d/'rc').read_text());res['motion_ok']=res['physical'] and res['rc']==0
  (d/'result.json').write_text(json.dumps(res,indent=2))
def handle(t,d,req):
 w=R/'ws'/t;w.mkdir(exist_ok=True)
 n=req['name']
 if n=='submit':
  if (R/('frozen-'+t)).exists():return dict(error='already frozen')
  if not (w/'run.sh').is_file():return dict(error='run.sh missing')
  shutil.copytree(w,R/('frozen-'+t),symlinks=True)
  (d/'submitted').write_text(str(time.time()))
  with (d/'judge.log').open('w') as f:sp.Popen(['python3',str(Z/'host.py'),'judge',t],stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,start_new_session=True)
  return dict(submitted=True)
 return run(t,w,d,req['arguments']['command'],(1.35 if t in 'tun' else .78) if n=='robot' else None)
if __name__=='__main__':
 t,u=sys.argv[1:3]
 if t=='judge':judge(u);sys.exit()
 d=R/'logs'/t/u
 try:ans=handle(t,d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans=dict(error='infrastructure failure, report this')
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
