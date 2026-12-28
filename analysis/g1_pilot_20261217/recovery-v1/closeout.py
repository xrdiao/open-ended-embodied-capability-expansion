from pathlib import Path
import os,sys,subprocess,json,time,fcntl,contextlib
Z=Path(__file__).resolve().parent
R=Z.parents[3]/'oce-g1-pilot-20261217'/'recovery-v1'
@contextlib.contextmanager
def lock(t):
 with (R/'logs'/t/'gate').open('a') as f:
  fcntl.flock(f,fcntl.LOCK_EX)
  yield
def checktime(t):return float((R/'logs'/t/'deadline').read_text())
def freeze(t,route,request=None):
 log=R/'logs'/t;w=R/'ws'/t;target=R/('frozen-'+t)
 if target.exists():return dict(error='already frozen')
 if not (w/'run.sh').is_file() or (w/'run.sh').is_symlink():
  if route=='automatic':(log/'no_entrypoint').write_text(str(time.time()))
  return dict(error='regular run.sh missing')
 w.rename(target)
 now=time.time()
 record=dict(submitted=True,route=route,slot=t,frozen_at=now,deadline=checktime(t),source_note=(target/'SOURCES.md').is_file())
 if request:
  (request/'submitted').write_text(str(now))
  record['request']=request.name
 (log/'freeze.json').write_text(json.dumps(record,indent=1))
 with (log/'judge.log').open('w') as f:
  subprocess.Popen([sys.executable,'-B',str(Z/'review.py'),t],cwd=Z,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
 return record
if __name__=='__main__':
 t=sys.argv[1]
 time.sleep(max(0,checktime(t)-time.time()))
 with lock(t):
  if not (R/('frozen-'+t)).exists():print(freeze(t,'automatic'),flush=True)
 (R/'logs'/t/'deadline_closed').write_text(str(time.time()))
