from pathlib import Path as P
import hashlib,sys,os,json,subprocess,tarfile,shutil,csv
from audit import A,D,C,read
root=D.parent
assert all((D/'runner/dispatch'/(s+'.closed.json')).exists() for s in read('SEATS.json')['order'])
paths=[]
def take(p):
 assert p.exists(),p
 if p.is_file(): paths.append(p)
 else:paths.extend(q for q in p.rglob('*') if q.is_file() and not q.is_symlink() and '__pycache__' not in q.parts)
for n in ['assets','public','practice','private','submitted','formal','evidence','frozen','runner/dispatch','seats','runner/local.json','runner/manifest.sha256','log','start_batch.sh']:
 take(D/n)
for mask in ['*.py','*.csv','*.json','*.md','*.sha256','runner/*.py']:
 for n in D.glob(mask):take(n)
for p,ids in [(D,read('SEATS.json')['order']),(C,['BB1','BB2','GB1'])]:
 for s in ids:
  for f in (p/'runner/channels'/s).iterdir():
   if f.is_file() and f.suffix in ('.json','.jsonl'):take(f)
  for f in (p/'scratch'/s).iterdir():
   if f.is_file() and f.suffix in ('.json','.log'):take(f)
  if p==C:
   for n in ['submitted','seats','evidence']:take(C/n/s)
   take(C/'frozen'/(s+'.json'))
   for f in (p/'runner/dispatch').glob(s+'.*.json'):take(f)
for n in ['SEATS.json','time_policy.py','sim.py','harness.py','RELEASE.sha256','DISPATCH.csv']:take(C/n)
for f in ['legacy/formal','legacy/results.json','dependency','records.zip','media.zip']:take(A/f)
for mask in ['*.py','*.csv','*.log','*.md','*.html']:
 for f in A.glob(mask):
  if f.name!='full.log':take(f)
paths=sorted(set(paths))
assert not any(p.name=='auth.json' or 'session' in p.parts for p in paths)
print(len(paths),sum(p.stat().st_size for p in paths))
def digest(f):
 h=hashlib.sha256()
 with f.open('rb') as stream:
  for b in iter(lambda:stream.read(1048576),b''):h.update(b)
 return h.hexdigest()
with (A/'MANIFEST.sha256').open('w') as out:
 for p in paths: print(digest(p),str(p.relative_to(root)),file=out)
paths.append(A/'MANIFEST.sha256')
arc=A/'OCE-1221d-evidence.tar.gz'
with tarfile.open(arc,'w:gz',compresslevel=2) as T:
 for p in paths:T.add(p,arcname=str(p.relative_to(root)),recursive=False)
print(arc.stat().st_size)
with tarfile.open(arc,'r|gz') as T:
 members={str(p.relative_to(root)):digest(p) for p in paths}
 for m in T:
  assert m.isfile(),m.name
  fp=T.extractfile(m);h=hashlib.sha256()
  for block in iter(lambda:fp.read(1048576),b''):h.update(block)
  assert members.pop(m.name)==h.hexdigest(),m.name
 assert not members
(A/'archive.sha256').write_text(digest(arc)+'  '+arc.name+'\n')
print('PASS',digest(arc))
