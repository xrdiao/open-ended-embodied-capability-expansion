import json,hashlib
from pathlib import Path
from host import R,Z
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def generate(t):
 ev=R/'eval'/t; base=R/'logs'/t
 audit=json.loads((Z/(t+'.audit.json')).read_text())
 proof={'chain':t,'arm':audit['arm'],'in_budget':False,'submitted_s':None,'wall_limit_s':1500,'executions':[]}
 for call in audit['calls']:
  if 'submitted_s' in call:proof.update(submitted_s=call['submitted_s'],in_budget=call['submitted_s']<=1500)
 for j in audit.get('scores',[]):
  p=ev/str(j['digit'])
  out=(p/'out').read_text(errors='replace') if (p/'out').exists() else ''
  lines=(p/'server.log').read_text(errors='replace').splitlines() if (p/'server.log').exists() else []
  row=dict(digit=j['digit'],client_rc=int((p/'rc').read_text()) if (p/'rc').exists() else None,receipt=(p/'sdk_receipt.json').exists(),server_ready=any('SIM_READY' in l for l in lines),type_diagnostic=any('invalid type object' in l for l in lines),readings=[l.strip()[:90] for l in out.splitlines() if l.strip().startswith('READ=')],error_lines=[l.strip()[:200] for l in out.splitlines() if l.strip().startswith(('ERROR','Traceback','RuntimeError'))][-3:])
  row['score']=None if j.get('invalid') else j['passed']
  proof['executions'].append(row)
 proof['paired_success']=proof['in_budget'] and len(proof['executions'])==2 and all(x['score'] is True for x in proof['executions'])
 return proof
rows=[generate(t) for t in 'abcdgh' if (Z/(t+'.audit.json')).exists()]
(Z/'outcomes.json').write_text(json.dumps(rows,indent=2))
for j in rows:print(j['chain'],j['submitted_s'],[(x['digit'],x['client_rc'],x['score'],x['type_diagnostic']) for x in j['executions']])

