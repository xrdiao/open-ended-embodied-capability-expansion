"""Receipt callback for the two final controllers; no repeated test execution."""
from pathlib import Path
import subprocess,sys,json,os,time,ctypes as C,select
Z=Path(__file__).resolve().parent
os.chdir(Z)
R=Z.parents[2]/'oce-z10-20261214'
lib=C.CDLL(None,use_errno=True)
fd=lib.inotify_init1(os.O_CLOEXEC|os.O_NONBLOCK)
seen=set()
def watch(path):
 if path in seen or not path.is_dir():return
 if lib.inotify_add_watch(fd,os.fsencode(path),8|128|256)<0:raise OSError(C.get_errno(),str(path))
 seen.add(path)
def on_ready(t):
 for d in [R/'eval',R/'eval'/t,R/'eval'/t/'0',R/'eval'/t/'1']:watch(d)
 trigger=Z/(t+'.audit.json')
 if not trigger.exists():return False
 try:a=json.loads(trigger.read_text())
 except json.JSONDecodeError:return False
 receipt=next((R/'logs'/t/item[0] for item in a['calls'] if (R/'logs'/t/item[0]/'submitted').exists()),None)
 if receipt:
  watch(receipt)
  for i in ('0','1'):
   try:json.loads((R/'eval'/t/i/'result.json').read_text())
   except (OSError,json.JSONDecodeError):
    if 'Traceback' in (receipt/'judge.log').read_text():raise RuntimeError(t+' scorer incomplete')
    return False
 subprocess.run([sys.executable,'audit.py',t],check=True)
 return True
watch(Z)
deadline=time.time()+3600
remaining=set('jk')
while remaining:
 remaining={t for t in remaining if not on_ready(t)}
 if not remaining:break
 if not select.select([fd],[],[],max(0,deadline-time.time()))[0]:raise TimeoutError(sorted(remaining))
 os.read(fd,65536)
subprocess.run([sys.executable,'summarize.py'],check=True)
Path('callback.json').write_text(json.dumps(dict(completed=['j','k'],time=time.time())))
os.close(fd)
