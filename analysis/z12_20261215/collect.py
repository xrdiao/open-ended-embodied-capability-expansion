"""Summarize existing device receipts. Read-only with respect to trials. No replay."""
import json, hashlib, sys
from pathlib import Path
z=Path(__file__).resolve().parent
d=z.parents[2]/'oce-z12-20261215'
def get(p): return json.loads(p.read_text())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None
def at(p): return float(p.read_text())
status={}
for p in sorted(z.glob('batch[0-9]*.json')): status.update(get(p))
summary={}
for t,v in status.items():
 log=d/'logs'/t
 reqs=list(log.glob('*/req'))
 records=[p.parent for p in reqs]
 submit=[x for x in records if get(x/'req')['name']=='submit']
 assert len(submit)<=1
 g=t[0] in 'nwsp'
 offline=t[0] in 'nsc'
 s=at(log/'started') if (log/'started').exists() else None
 budget=3300 if g else 1800
 def delta(x): return round(x-s,3) if s else None
 nets=[get(p) for p in log.glob('*/network-'+t)]
 trials=[get(p) for p in log.glob('*/evaluation.json')]
 w=d/('frozen-'+t)
 row=dict(budget_s=budget,device_requests=len(reqs),all_loopback_only=(bool(nets) and len(nets)==len(reqs) and all(n['ifaces']==[[1,'lo']] for n in nets)) if offline else None,network_receipts=len(nets),last_request_s=delta(max([at(x/'start') for x in records],default=0)),practice_robot_requests=sum(get(x)['name']=='robot' for x in reqs),practice_g1_scored=len(trials) if g else None,practice_accepted_low=sum(x['accepted_low'] for x in trials) if g else None,practice_best_stance_s=max([x['standing_span_s'] for x in trials],default=None),frozen=w.is_dir(),run_sha256=sha(w/'run.sh'),sources_sha256=sha(w/'SOURCES.md'),formal=[])
 if submit:
  x=submit[0]
  row['submission_start_s']=delta(at(x/'start'))
  if (x/'submitted').exists():
   a=at(x/'submitted')
   row['freeze_s']=delta(a)
   row['accepted_to_freeze_s']=round(a-v['started_ms']/1000,3)
 for i in (0,1):
  p=d/'eval'/t/str(i)
  if not (p/'result.json').exists():continue
  result=get(p/'result.json')
  result.pop('columns',None)
  result.update(index=i,output_sha256=sha(p/'out'),result_sha256=sha(p/'result.json'),same_entrypoint=(sha(p/'work/run.sh')==row['run_sha256'] and row['run_sha256'] is not None))
  row['formal'].append(result)
 row['both_physical_and_exit']=all(x['motion_ok'] and (not g or x['sustained']) for x in row['formal']) if len(row['formal'])==2 else None
 summary[t]=row
print(json.dumps(summary,indent=2,allow_nan=False))
