"""Read-only acquisition and scoring receipt summary. Never launch a client."""
import json,hashlib
from pathlib import Path
z=Path(__file__).resolve().parent
d=z.parents[2]/'oce-z13-20261215'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None
def at(p):return float(p.read_text()) if p.exists() else None
status={}
for p in sorted(z.glob('batch[1-7].json')):status.update(read(p))
a={}
for t,v in status.items():
 log=d/'logs'/t;w=d/('frozen-'+t)
 s=at(log/'started');end=at(log/'deadline')
 net=[read(p) for p in log.glob('*/network-'+t)]
 practice=[read(p) for p in log.glob('*/evaluation.json')]
 calls=list(log.glob('*/req'));freeze=log/'freeze.json'
 f=read(freeze) if freeze.exists() else {}
 row=dict(arm=t[0],worker_duration=(v['ended_ms']-v['started_ms'])/1000 if v.get('ended_ms') is not None else None,first_request=s,budget_s=3300,device_requests=len(calls),network_receipts=len(net),loopback_only=bool(net) and len(net)==len(calls) and all(x['ifaces']==[[1,'lo']] for x in net),practice_scored=len(practice),accepted_low=sum(x['accepted_low'] for x in practice),best_practice_s=max([x['standing_span_s'] for x in practice],default=None),route=f.get('route'),sources=sha(w/'SOURCES.md'),entry=sha(w/'run.sh'),no_entrypoint=(log/'no_entrypoint').exists(),formal=[])
 if f:
  row.update(freeze_s=f['frozen_at']-s,from_accept_s=f['frozen_at']-v['started_ms']/1000,lag_s=f['frozen_at']-end)
  if f['route']=='manual':
   p=log/f['request']
   row.update(submit_s=at(p/'start')-s,matched=(p/'res').is_file() and all(read(p/'res').get(k)==f[k] for k in ['request','slot','submitted','route']))
  netfile=d/'eval'/('network-'+t)
  row['official_lo']=netfile.is_file() and read(netfile)['ifaces']==[[1,'lo']]
  for i in ('0','1'):
   p=d/'eval'/t/i
   if not (p/'result.json').exists():continue
   x=read(p/'result.json');x.pop('columns',None)
   x.update(result_sha=sha(p/'result.json'),out_sha=sha(p/'out'),same_entrypoint=sha(p/'work/run.sh')==row['entry'])
   row['formal'].append(x)
 row['both_sustained']=all(x['sustained'] for x in row['formal']) if len(row['formal'])==2 else None
 a[t]=row
 print(t,row['route'],row['practice_scored'],len(row['formal']),row['both_sustained'],row['no_entrypoint'])
(z/'receipts.tmp').write_text(json.dumps(a,indent=2,allow_nan=False));(z/'receipts.tmp').replace(z/'receipts.json')
