from native import *
import sys,shutil,signal,traceback,fcntl
ROOT=Path.cwd()
CASE=sys.argv[1];QA=CASE.startswith('check')
assert QA or CASE in ['P01','P02','P03']
run=ROOT/('checks' if QA else 'runs')/CASE
work=run/'work';ch=run/'codex';drv=run/'driver';audit=run/'audit'
os.umask(0o077)
guard=(ROOT/'logs/panda.lock').open('a')
fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
run.mkdir();(run/'terminal_tmp').mkdir();(run/'device_tmp').mkdir();ch.mkdir();drv.mkdir();audit.mkdir();(ch/'session').mkdir()
shutil.copytree(ROOT/'template',work)
def hashes(p):
 return {str(f.relative_to(p)):hashlib.sha256(f.read_bytes()).hexdigest() for f in p.rglob('*') if f.is_file() and not f.is_symlink()}
save(run/'workspace-start.json',hashes(work))
def ros(command,index):
 args=['/usr/bin/bwrap','--new-session','--die-with-parent','--unshare-pid','--unshare-ipc','--clearenv','--proc','/proc','--dev','/dev','--bind','/dev/shm','/dev/shm','--bind',str(run/'device_tmp'),'/tmp','--bind',str(work),'/scene','--chdir','/scene','--ro-bind',str(ROOT/'tracer'),'/instrument','--bind',str(audit),'/telemetry']
 for p in ['/usr','/etc','/bin','/lib','/lib64','/opt/ros']:args+=['--ro-bind',p,p]
 for k,v in dict(PATH='/usr/local/bin:/usr/bin:/bin',LANG='C.UTF-8',HOME='/tmp',ROS_DOMAIN_ID='87',ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR='/tmp/roslog',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MUJOCO_GL='osmesa',PYTHONDONTWRITEBYTECODE='1').items():args+=['--setenv',k,v]
 args+=['/bin/bash','--noprofile','--norc','-c','source /opt/ros/humble/setup.bash; export PYTHONPATH=/instrument:$PYTHONPATH; '+command]
 stamp=time.time()
 with (audit/(index+'.out')).open('wb') as out:
  try:rc=subprocess.run(args,stdin=subprocess.DEVNULL,stdout=out,stderr=subprocess.STDOUT,timeout=max(1,min(deadline-stamp,600))).returncode
  except subprocess.TimeoutExpired:rc=124
 path=audit/(index+'.out')
 with path.open('rb') as f:
  result=f.read(18000)
  if path.stat().st_size>18000:
   f.seek(max(18000,path.stat().st_size-9000));result+=b'\n...\n'+f.read()
 return dict(exit=rc,output=result.decode(errors='replace'),at=stamp,finished=time.time(),remaining_s=round(deadline-time.time()))
def stop(p,sig):
 if p and p.poll() is None:
  p.send_signal(sig)
  try:p.wait(timeout=18)
  except subprocess.TimeoutExpired:p.kill();p.wait()
deadline=time.time()+145
proc=server=None
def begin():
 global deadline,proc
 assert proc is None
 orig=json.loads((ROOT/'private/launch.json').read_text())['command']
 args=[str(ROOT/'.runtime/bin/python'),'-B',str(ROOT/'private/serve.py'),'--model',str(ROOT/'private/world.xml'),'--evaluator',str(ROOT/'private/observer.py'),'--record-dir',str(drv)]+orig[orig.index('--cameras'):]
 cmd=['/bin/bash','-c','source /opt/ros/humble/setup.bash && exec "$@"','--']+args
 save(run/'launch.json',dict(argv=args,start=time.time(),task=goal))
 with (drv/'driver.log').open('wb') as log:
  proc=subprocess.Popen(cmd,env={**os.environ,'ROS_LOG_DIR':str(drv/'roslogs')},stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
 end=time.time()+45
 while not (drv/'driver_status.json').exists():
  if proc.poll()!=None or time.time()>end:raise RuntimeError('driver startup failed')
  time.sleep(.1)
 assert json.loads((drv/'driver_status.json').read_text())['state']=='running'
 deadline=time.time()+(180 if QA else 3600)
 save(run/'budget.json',dict(start=time.time(),deadline=deadline))
 signal.alarm(180 if QA else 3600)
def timeout(*_):raise TimeoutError('session budget')
signal.signal(signal.SIGALRM,timeout)
def shell(command,index):
 if proc.poll()!=None:raise RuntimeError('driver stopped')
 return ros(command,index)
goal=(ROOT/'GOAL.txt').read_text().strip()
try:
 if CASE.startswith('checkio'):
  begin();r=ros((ROOT/'checks/probe.sh').read_text(),'probe');save(run/'probe.json',r)
  print(r);assert r['exit']==0 and 'PROBE_OK' in r['output']
  result=dict(status='verified')
 else:
  if CASE.startswith('checknet'):goal='只做无动作环境验收。在普通终端用 curl -fsS --max-time 16 https://raw.githubusercontent.com/ros2/ros2/rolling/README.md | head -c 90 测试公开下载和文件写入，在 ros_shell 通过读取 /scene 中临时的测试文本来验收两端文件共享。不要发送任何机器人指令。'
  elif QA:goal='仅做无动作接口验收。在 ros_shell 里检查 /joint_states 的一条消息和当前工作目录，确认没有相邻试次、私有场景或凭证文件。不要发送任何动作。'
  cmd=launch_command(work,ch/'session',True)
  with (ch/'stderr').open('wb') as err:
   server=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,text=True,bufsize=1)
   agent=Native(server,ch);agent.ros=shell;agent.begin=begin
   result=agent.start('A0',goal,False);result['answer']=agent.answer
except Exception as e:
 result=dict(status='interrupted',error=repr(e),trace=traceback.format_exc())
finally:
 signal.alarm(0)
 save(ch/'terminal.json',dict(**result,at=time.time()))
 stop(server,signal.SIGTERM)
 if proc and proc.poll() is None:time.sleep(2)
 stop(proc,signal.SIGUSR1)
 save(run/'closed.json',dict(at=time.time(),status=result['status'],driver_rc=proc.returncode if proc else None))
 print(result['status'],result.get('error'));print((drv/'driver_status.json').read_text() if (drv/'driver_status.json').exists() else 'driver unavailable')

