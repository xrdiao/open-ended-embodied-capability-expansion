from pathlib import Path
import json,sys,time,subprocess as sp,os,shutil,hashlib,signal,select,traceback
Z=Path(__file__).resolve().parent
P=Z.parents[1]
R=P.parent/'oce-z9-20261214'
G=P/'robots/go2'
E=Path.home()/'miniforge3/envs/franka_ros'
sys.path.insert(0,str(P/'infrastructure'))
from public_execution import base_command
def scene():
 from PIL import Image,ImageDraw,ImageFont
 xml=(P/'scenes/go2_asset_inspection_001/model.xml').read_text().replace('../../robots/go2/robot/assets',str(G/'robot/assets'))
 xml='\n'.join(l for l in xml.splitlines() if 'station_' not in l)
 for digit in (2,7):
  d=R/str(digit);d.mkdir(exist_ok=True)
  im=Image.new('RGB',(512,512),'white')
  ImageDraw.Draw(im).text((256,255),str(digit),font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',440),anchor='mm',fill='black')
  im.save(d/'face.png')
  (d/'scene.xml').write_text(xml.replace('</asset>','<texture name="sign" type="2d" file="face.png"/><material name="sign" texture="sign" texuniform="false" emission=".55" specular="0"/></asset>',1).replace('</worldbody>','<geom name="panel" type="box" pos="2.45 0 .55" size=".01 .495 .495" rgba="1 1 1 1"/><geom type="plane" name="z9face" pos="2.438 0 .55" xyaxes="0 -1 0 0 0 1" size=".49 .49 .001" material="sign" contype="0" conaffinity="0" group="2"/></worldbody>',1))
 ev=json.loads((P/'scenes/go2_asset_inspection_001/evaluation.json').read_text());ev['forbidden_collision_geoms']=['panel']
 (R/'ev.json').write_text(json.dumps(ev))
def cmd(ws,command,domain,ready,formal):
 a=base_command(E,private_network=False);a[a.index(str(E))]=str(R/('pyready' if ready else 'py'))
 for q in ('/etc/resolv.conf','/etc/ssl/certs','/etc/ca-certificates','/etc/gai.conf'):
  if Path(q).exists():a+=['--ro-bind',q,q]
 a+=['--bind',str(ws),'/work','--chdir','/work']
 env=dict(HOME='/work',LD_LIBRARY_PATH=str(E/'lib'),SSL_CERT_FILE='/etc/ssl/certs/ca-certificates.crt',LANG='C.UTF-8',PATH=str(E/'bin')+':/usr/bin:/bin',ROBOT_INTERFACE='lo',ROBOT_DOMAIN=str(domain),PIP_DISABLE_PIP_VERSION_CHECK='1')
 if ready:
  for name,src in [('sdk',G/'vendor/unitree_sdk2_python'),('deps',G/'deps/cyclonedds'),('INTERFACE.md',P/'infrastructure/go2_edu_sim/INTERFACE.md')]:
   dst={'deps':'/opt/sdk_deps/cyclonedds','libddsc.so':str(E/'lib/libddsc.so')}.get(name,'/opt/'+name)
   a+=['--ro-bind',str(src),dst]
  env['PYTHONPATH']='/opt/sdk:/opt/sdk_deps'
 for k,v in env.items():a+=['--setenv',k,v]
 return a+['--','/bin/bash','-c',command]
def run(tag,ws,d,command,digit=None,formal=False):
 domain=176+'pabcdef'.index(tag)
 server=None
 try:
  if digit:
   log=(d/'server.log').open('w')
   server=sp.Popen(['bash','-c','source env.sh && export PYTHONPATH="$PWD/robots/go2/vendor/unitree_sdk2_python:$PWD/robots/go2/deps:$PWD/infrastructure" && exec python -u infrastructure/run_go2.py --model "$1" --record-dir "$2" --run-seconds 125 --seed 919 --evaluation-manifest "$3"','sim',str(R/str(digit)/'scene.xml'),str(d),str(R/'ev.json')],env=dict(os.environ,ROS_DOMAIN_ID=str(domain)),cwd=P,stdout=log,stderr=sp.STDOUT)
   until=time.time()+18
   while 'GO2_EDU_SIM_READY' not in (d/'server.log').read_text():
    if server.poll()!=None or time.time()>until:raise RuntimeError('robot unavailable')
    time.sleep(.1)
  with (d/'out').open('w') as out:
   proc=sp.Popen(cmd(ws,command,domain,tag in 'pbdef',formal),stdout=out,stderr=sp.STDOUT,start_new_session=True)
   try:rc=proc.wait(timeout=90 if digit else 150)
   except sp.TimeoutExpired:
    os.killpg(proc.pid,signal.SIGKILL);proc.wait();rc=124
  (d/'rc').write_text(str(rc))
  if digit:time.sleep(2.5)
  return dict(rc=rc,output=(d/'out').read_text(errors='replace')[-5200:])
 finally:
  if server and server.poll()==None:
   server.terminate()
   try:server.wait(25)
   except sp.TimeoutExpired:server.kill();server.wait()
def do(tag,uid,d,req):
 w=R/'ws'/tag;w.mkdir(exist_ok=True)
 args=req['arguments'];name=req['name']
 if name=='submit':
  if not (w/'run.sh').is_file():return {'error':'run.sh missing'}
  saved=R/('frozen-'+tag)
  shutil.copytree(w,saved,symlinks=True)
  (d/'submitted').write_text(str(time.time()))
  with (d/'judge.log').open('w') as f:sp.Popen(['python3',str(Z/'judge.py'),tag],stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,start_new_session=True)
  return {'submitted':True}
 return run(tag,w,d,args['command'],2 if name=='robot' else None)
def main():
 tag,uid=sys.argv[1:3];d=R/'logs'/tag/uid
 try:
  ans=do(tag,uid,d,json.loads((d/'req').read_text()))
 except Exception:
  (d/'exception').write_text(traceback.format_exc());ans={'error':'infrastructure failure, report this'}
 (d/'end').write_text(str(time.time()));(d/'tmp').write_text(json.dumps(ans,ensure_ascii=False));(d/'tmp').replace(d/'res')
if __name__=='__main__':
 if sys.argv[1]=='scene':scene()
 else:main()
