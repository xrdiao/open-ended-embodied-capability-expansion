#!/usr/bin/python3 -B
"""RD public entry point. Workspaces are private to a session. An id is executed at most once."""
import json,os,sys,time,re,subprocess as sp
from pathlib import Path
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-g1-pilot-20261217'
t=Path.cwd().name.removeprefix('device-')
assert t in ['a0-1', 'a1-1', 'a2-1', 'a1-2', 'a2-2', 'a0-2', 'a2-3', 'a0-3', 'a1-3'] and Path.cwd()==R/('device-'+t)
op,u=sys.argv[1:]
assert op in ('shell','robot','submit','result') and re.fullmatch('[a-zA-Z0-9_-]{1,48}',u)
os.umask(0o077)
L=R/'logs'/t
assert L.is_dir() and (R/'ADMITTED').is_file()
d=L/u
def reply():
 if not d.is_dir():sys.exit('unknown id')
 until=time.monotonic()+13
 while not (d/'res').exists() and time.monotonic()<until:time.sleep(.15)
 if (d/'res').exists():print((d/'res').read_text())
 else:print(json.dumps(dict(pending=u)))
if op=='result' or d.exists():
 reply()
 sys.exit()
cmd=sys.stdin.read() if op!='submit' else ''
if op!='submit' and not cmd.strip():sys.exit('command required on stdin')
if len(cmd.encode())>96000:sys.exit('command too large')
from closeout import lock,checktime
with lock(t):
 now=time.time()
 started=L/'started'
 if not started.exists():
  started.write_text(str(now))
  (L/'deadline').write_text(str(now+3300))
  with (L/'close.log').open('w') as f:
   sp.Popen([sys.executable,'-B',str(Z/'closeout.py'),t],stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,cwd=Z,start_new_session=True)
 if now>=checktime(t):sys.exit('closed: time budget expired')
 if (R/('frozen-'+t)).exists():sys.exit('closed: submitted')
 for p in L.iterdir():
  if p.is_dir() and not (p/'res').exists():sys.exit('wait for id '+p.name+' with result')
 d.mkdir()
 (d/'req').write_text(json.dumps(dict(name=op,arguments=dict(command=cmd)),ensure_ascii=False))
 (d/'start').write_text(str(now))
 with (d/'log').open('w') as f:
  sp.Popen(['/usr/bin/python3','-B',str(Z/'host.py'),t,u],cwd=Z,stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT,start_new_session=True)
reply()
