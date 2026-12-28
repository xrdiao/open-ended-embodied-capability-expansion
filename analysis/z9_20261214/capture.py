"""Export audit records only. Run after the native solver has finished."""
import json,hashlib,sys,time
from pathlib import Path
from host import R,Z
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def dossier(t):
 identity=json.loads((Z/(t+'.identity.json')).read_text())
 calls=[]
 for uid in identity['calls']:
  d=R/'logs'/t/uid
  if not d.is_dir():
   calls.append(dict(uid=uid,missing=True));continue
  req=json.loads((d/'req').read_text())
  it=dict(uid=uid,kind=req['name'],command_sha256=hashlib.sha256(req['arguments'].get('command','').encode()).hexdigest(),offset_s=round(float((d/'start').read_text())-identity['started'],3))
  if (d/'end').exists():it['duration_s']=round(float((d/'end').read_text())-float((d/'start').read_text()),3)
  if (d/'out').exists():it['out']=sha(d/'out')
  if (d/'rc').exists():it['rc']=int((d/'rc').read_text())
  if (d/'submitted').exists():it['submitted_s']=round(float((d/'submitted').read_text())-identity['started'],3)
  if (d/'sdk_receipt.json').exists():
   f=d/'sdk_receipt.json';j=json.loads(f.read_text());it.update(telemetry=sha(f),video=j['counters']['video_served'],sport=j['counters']['sport_requests'],end=j['private_trajectory'][-1] if j['private_trajectory'] else None)
  calls.append(it)
 ev=R/'eval'/t
 info={'tag':t,'arm':'cold' if t in 'acgh' else 'prepared','identity':identity,'calls':calls}
 if (ev/'results.json').exists():
  info['scores']=json.loads((ev/'results.json').read_text())
  info['manifest_sha256']=sha(ev/'manifest.json')
  info['receipt_hashes']={str(p.relative_to(ev)):sha(p) for digit in ('2','7') for p in (ev/digit).iterdir() if p.is_file()}
 (Z/(t+'.audit.json')).write_text(json.dumps(info,indent=2))
 print(t,[(c.get('submitted_s')) for c in calls if 'submitted_s' in c],[(j['digit'],j.get('passed')) for j in info.get('scores',[])])
for t in sys.argv[1]:dossier(t)
