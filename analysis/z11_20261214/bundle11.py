from pathlib import Path
import json,shutil,hashlib
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z11-20261214'
P=Z.parents[2]/'oce-paper-20261212'/'v8-source'
D=P/'data'/'z11'
D.mkdir(parents=True,exist_ok=True)
for name in ['PROTOCOL.md','CONTRAST.md','AUDIT.md','core.md','freeze.sha256','contrast.sha256','freeze.time','contrast.time','j_score.py','compare_fork.py','collect.py','fork_pre.py','g1_fork.py','contrast.py','fork_host.py','g1_hold.py','g1.py','device.py','serial_host.py','export_fig.py','receipts.json','contrasts.json']:
 shutil.copyfile(Z/name,D/name)
for name in ['heights.py','heights.json']:shutil.copyfile(Z/name,P/name)
audit=json.loads((Z/'native_summary.json').read_text())
for t,j in audit.items():
 j['contexts']=[{k:c[k] for k in ('model','effort','service_tier')} for c in j['contexts']]
 for k in ('thread','turn','work'):j.pop(k,None)
 j['peer_summary']={k.split('_',1)[1]:v for k,v in j['peer_summary'].items()}
(D/'native.json').write_text(json.dumps(audit,indent=2))
for t in 'ab':
 dst=D/t;dst.mkdir(exist_ok=True)
 frozen=R/('frozen-'+t)
 manifest=json.loads((Z/(t+'.manifest.json')).read_text())
 shutil.copyfile(Z/(t+'.manifest.json'),dst/'manifest.json')
 (dst/'task.txt').write_text((Z/('task-'+t+'.txt')).read_text().replace('redacted-device-01','[SYSU]').replace(str(R),'[STUDY]'))
 for p in [*frozen.glob('*.py'),frozen/'run.sh',frozen/'SOURCES.md']:
  assert hashlib.sha256(p.read_bytes()).hexdigest()==manifest[p.name]
  shutil.copyfile(p,dst/p.name)
 for i in '01':
  e=R/'eval'/t/i
  for name in ['out','result.json']:
   shutil.copyfile(e/name,dst/(i+'.'+name))
  for cond in ['full','zero']:
   c=R/'contrast'/(t+i+'-'+cond)
   shutil.copyfile(c/'out',dst/(i+'.'+cond+'.txt'))
