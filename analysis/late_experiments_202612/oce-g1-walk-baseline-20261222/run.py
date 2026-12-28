"""Re-evaluate two frozen walk-only callers; supply a new output folder."""
import sys, json, csv, hashlib, os
from pathlib import Path as P
from collections import Counter
os.chdir(P(__file__).resolve().parent)
import harness as H
from time_policy import limits
def sha(p):
    return hashlib.sha256(P(p).read_bytes()).hexdigest()
def read(p):return json.loads(P(p).read_text())
assert all(sha(k)==v for k,v in read('inputs.json').items())
plan=read('design.json')
dest=P(sys.argv[1])
dest.mkdir(exist_ok=False)
rows=[]
for key,src in plan['programs'].items():
    folder=P(src).parent
    data=P(src).read_text()
    for i in plan['cases']:
        out=dest/key/str(i)
        r=H.evaluate('stairs',i,data,out,extra=folder/'extra',prior={})
        assert sha(src)==sha(out/'solve.py')
        assert read(out/'metadata.json')==read(f'reference/{i}/metadata.json')
        assert r['limits']==limits('stairs')
        assert r['status'] in ('safety','done','timeout'),(out,r)
        tr=[json.loads(line) for line in (out/'trace.jsonl').open()]
        assert tr[0][1]==read(f'reference/{i}/initial.json')
        assert len(tr)==r['steps']+1
        assert all(set(cmd)=={'velocity'} for _,_,cmd in tr[:-1])
        assert set(tr[-1][2]) in ({'done'},{'velocity'})
        assert r['steps']>0 and r['status']!='timeout' or r['steps']==9000
        assert tr[0][2]['velocity'][0]==float(key)
        x=[o['q'][0] for n,o,cmd in tr]
        row=dict(speed_m_s=key,case=i,success=int(r['success']),goal=int(r['goal']),safe=int(r['safe']),status=r['status'],events='|'.join(r['events']),steps=r['steps'],sim_seconds=r['simulation_seconds'],max_x_m=round(max(x),6),final_x_m=round(x[-1],6),final_z_m=round(tr[-1][1]['q'][2],6))
        rows.append(row)
    print('speed',key,'passed',sum(r['success'] for r in rows if r['speed_m_s']==key),'of 8')
with (dest/'cases.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
summary={s:dict(passed=sum(a['success'] for a in rows if a['speed_m_s']==s),trials=8,events=dict(Counter(a['events'] or "no_flag" for a in rows if a['speed_m_s']==s))) for s in plan['programs']}
(dest/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print('Verified inputs, observations and scoring conditions for all 16 runs.')

