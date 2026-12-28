"""Summarize recorded receipts only. No simulator launch. Eligibility requires independent process and resource audit."""
from pathlib import Path
import json,hashlib
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z11-20261214'
J=Z.parents[2]/'oce-z10-20261214'/'eval'/'j'
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for b in iter(lambda:f.read(1024**2),b''): h.update(b)
 return h.hexdigest()
def read(p):
 return json.loads(p.read_text()) if p.is_file() else None
def out(name,x):
 p=Z/name;tmp=p.with_suffix('.partial')
 tmp.write_text(json.dumps(x,ensure_ascii=False,indent=1));tmp.replace(p)
for line in (Z/'freeze.sha256').read_text().splitlines():
 h,n=line.split();assert sha(Z/n)==h,n
records={}
for t,meta in read(Z/'dispatch.json').items():
 L=R/'logs'/t
 if not (L/'started').exists():print(t,'no requests');continue
 start=float((L/'started').read_text())
 rec=records[t]=dict(thread=meta['native']['threadId'],accepted=meta['start'],first_call=start,requests=[],runs=[],freeze=None)
 for d in sorted([d for d in L.iterdir() if (d/'start').exists()],key=lambda d:float((d/'start').read_text())):
  req=read(d/'req');ans=read(d/'res') or {}
  ev=dict(id=d.name,tool=req['name'],start=float((d/'start').read_text()),rc=ans.get('rc'),error=ans.get('error'),hashes={n:sha(d/n) for n in ('req','res','out','end','exception') if (d/n).is_file()})
  rec['requests'].append(ev)
  if (d/'submitted').exists():
   assert rec['freeze'] is None
   rec['freeze']=float((d/'submitted').read_text())
   rec['device_s']=round(rec['freeze']-start,3)
   rec['dispatch_s']=round(rec['freeze']-meta['start'],3)
   rec['submit_requested_s']=round(ev['start']-start,3)
 if rec['freeze']:
  frozen=R/('frozen-'+t)
  files={str(p.relative_to(frozen)):sha(p) for p in sorted(frozen.rglob('*')) if p.is_file() and not p.is_symlink()}
  out(t+'.manifest.json',files)
  rec['manifest_sha256']=sha(Z/(t+'.manifest.json'))
  rec['sources']='SOURCES.md' in files
 for i in ('0','1'):
  d=R/'eval'/t/i
  if not (d/'result.json').exists():continue
  a=read(d/'result.json')
  a['case_index']=i
  a['hashes']={f.name:sha(f) for f in d.iterdir() if f.is_file()}
  a['same_reset_as_j']=a['hashes']['reset.npz']==sha(J/i/'reset.npz')
  assert a['sustained']==bool(a['physical'] and a['rc']==0 and a['post_exit_stance'] and not a['fell_back_after_success'])
  rec['runs'].append(a)
 rec['both_sustained']=all(x['sustained'] for x in rec['runs']) if len(rec['runs'])==2 else None
 rec['audit_required']='Check native, tool invocations, time, source use, reset and observations before admitting.'
 print(t,len(rec['requests']),rec.get('device_s'),len(rec['runs']),rec['both_sustained'])
out('receipts.json',records)
