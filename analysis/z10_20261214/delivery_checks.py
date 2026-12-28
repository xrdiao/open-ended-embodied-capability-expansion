from pathlib import Path
import json,hashlib
Z=Path(__file__).resolve().parent
read=lambda t,s:json.loads((Z/(t+'.'+s+'.json')).read_text())
j={t:read(t,'joined') for t in 'tuvwopqxkjmnyz'}
assert sum(e['infra'] for t in j for e in j[t]['events'])==2
assert all(e['return_delivered'] for x in j.values() for e in x['events'])
assert all(len(j[t]['runs'])==2 for t in 'tuvwopqxkj')
assert all(x['motion_pair']==(t in 'uvwopqkj') for t,x in j.items())
assert all(j[t]['native_exit']==0 and (j[t]['frozen_s'] or 0)<j[t]['budget_s'] for t in j)
assert len(set(x['thread'] for x in j.values()))==len(j)-1 and j['x']['thread']==j['j']['thread']
a,b,c=(read(t,'manifest') for t in 'xjk')
assert a['policy/supermimic_weights.npz']==b['policy/supermimic_weights.npz']==c['assets/recovery_actor.npz']
for n in (0,1):
 assert len({j[t]['runs'][n]['initial_sha256'] for t in 'xjk'})==1
 assert all(j[t]['runs'][n]['task_status']=='PASS' for t in 'xjk')
 assert j['j']['runs'][n]['sustained']
 assert not j['x']['runs'][n]['end_stable'] and not j['k']['runs'][n]['end_stable']
for t in 'jk':
 assert hashlib.sha256((Z/(t+'.audit.json')).read_bytes()).hexdigest()==read(t,'terminal')['sha256']
print('Sessions',len(j),'threads',len(set(x['thread'] for x in j.values())),'joined requests',sum(len(x['events']) for x in j.values()),'frozen client runs',sum(len(x['runs']) for x in j.values()))
