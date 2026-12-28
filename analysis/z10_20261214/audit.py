"""Join independent native receipts, host records and formal launches; fail on mismatched identities."""
from pathlib import Path
import json,hashlib,sys,math
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z10-20261214'
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for c in iter(lambda:f.read(1024*1024),b''):h.update(c)
 return h.hexdigest()
def audit(t):
 a=json.loads((Z/(t+'.audit.json')).read_text())
 assert a['model']=='gpt-6.2-sol' and a['effort']=='high'
 assert 'service_tier="default"' in a['requested'] and a.get('service_tier') in (None,'default')
 alias=dict(u='t',v='c',w='c').get(t,t)
 assert sha(Z/('task-'+alias+'.txt'))==a['hashes'][t+'.prompt']
 src='cli_j.py' if t=='j' else 'cli_g.py' if t in 'xk' else 'cli.py'
 assert sha(Z/(src if t in 'xkj' else 'client_cli.py'))==a['hashes'][src]
 events=[];submitted=None
 for uid,orig,reply in a['calls']:
  d=R/'logs'/t/uid
  if not (d/'req').exists():
   events.append(dict(id=uid,delivery='missing'));continue
  req=json.loads((d/'req').read_text())
  assert sha(d/'req')==orig,(uid,'request')
  if reply:assert sha(d/'res')==reply,(uid,'response')
  if (d/'submitted').exists():submitted=float((d/'submitted').read_text())
  events.append(dict(id=uid,tool=req['name'],return_delivered=reply is not None,rc=int((d/'rc').read_text()) if (d/'rc').exists() else None,infra=(d/'exception').exists(),start=float((d/'start').read_text()),elapsed=round(float((d/'end').read_text())-float((d/'start').read_text()),3) if (d/'end').exists() else None,output_sha=sha(d/'out') if (d/'out').exists() else None))
 frozen=R/('frozen-'+t)
 if frozen.is_dir():
  files={str(p.relative_to(frozen)):sha(p) for p in sorted(frozen.rglob('*')) if not p.is_symlink() and p.is_file()}
  (Z/(t+'.manifest.json')).write_text(json.dumps(files,indent=1))
 runs=[]
 for n in ('0','1'):
  d=R/'eval'/t/n
  if not (d/'result.json').exists():continue
  result=json.loads((d/'result.json').read_text())
  result['hashes']={p.name:sha(p) for p in d.iterdir() if p.is_file()}
  if t in 'vw':
   rx=[int(l.split()[2]) for l in (d/'wire').read_text().splitlines() if l.split()[1]=='RX']
   result['rx_opcodes']={k:rx.count(k) for k in set(rx)}
  if t in 'tuopq':
   rows=[json.loads(l) for l in (d/'trace').read_text().splitlines()]
   result['end_x']=rows[-1][2]
   result['trajectory_10Hz']=[[round(e[i],5) for i in (1,2,3)] for e in rows[::10]]
  runs.append(result)
 rec=dict(session=t,thread=a['thread'],native_exit=a['end'][1],web_actions=len(a['search']),frozen_s=round(submitted-a['started'],2) if submitted else None,elapsed_s=round(a['end'][0]-a['started'],2),budget_s=1680 if t=='j' else 3300 if t in 'xk' else 1800,events=events,runs=runs,motion_pair=len(runs)==2 and all(r['motion_ok'] for r in runs))
 (Z/(t+'.joined.json')).write_text(json.dumps(rec,indent=1))
 print(t,'elapsed',rec['elapsed_s'],'freeze',rec['frozen_s'],'requests',len(events),'web',rec['web_actions'],'infra',sum(e.get('infra',False) for e in events),'n',len(runs),'motion',rec['motion_pair'])
if __name__=='__main__':
 for t in sys.argv[1]:audit(t)
