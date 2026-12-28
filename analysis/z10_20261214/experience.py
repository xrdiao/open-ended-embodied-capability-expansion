"""Prepare a separate experience view. Only explicit public text exports enter.
Never mount a source directory. Links are opt-in at subsequent experiments.
"""
from pathlib import Path
import re,json,hashlib,shutil
def digest(b):return hashlib.sha256(b).hexdigest()
def stage(dest,exports,parent=None):
 dest=Path(dest);dest.mkdir()
 index={}
 for key,(label,public_text) in exports.items():
  assert re.fullmatch('[a-z0-9_-]+',key)
  raw=public_text.encode()
  (dest/(key+'.txt')).write_bytes(raw)
  index[key]=dict(context=label,sha256=digest(raw))
 if len(index)<2:raise ValueError('Need multiple public sources')
 parent_id=None
 if parent:
  parent=Path(parent)
  parent_id=json.loads((parent/'record.json').read_text())['version']
  for p in ('SKILL.md','skill.py','skill.json','test_skill.py'):
   (dest/'previous').mkdir(exist_ok=True)
   shutil.copyfile(parent/p,dest/'previous'/p)
 (dest/'index.json').write_text(json.dumps(dict(parent=parent_id,sources=index),indent=2,ensure_ascii=False))
def register(view,workspace,shelf,execute):
 """execute(argv) runs in an isolated offline client with /work and /evidence only."""
 index=json.loads((Path(view)/'index.json').read_text());work=Path(workspace)
 files={}
 for name in ('SKILL.md','skill.json','skill.py','test_skill.py'):
  p=work/name
  if p.is_symlink() or not p.is_file() or p.stat().st_size>32000:raise ValueError(name)
  files[name]=p.read_bytes()
 meta=json.loads(files['skill.json'])
 for key in ('effect','inputs','limits','negative','evidence'):
  if not meta.get(key):raise ValueError('missing '+key)
 ids=set(meta['evidence'])
 if not ids.issubset(index['sources']) or len(ids)<2:raise ValueError('insufficient or unknown sources')
 # Each candidate runs from a fresh, minimal immutable directory, no old task programs.
 checks=[execute(files,'test_skill.py')]
 if index['parent']:
  checks.append(execute({**files,'test_skill.py':(Path(view)/'previous/test_skill.py').read_bytes()},'test_skill.py'))
 if any(x['rc'] for x in checks):return dict(accepted=False,checks=checks)
 record=dict(**index,files={k:digest(v) for k,v in files.items()})
 version=digest(json.dumps(record,sort_keys=True).encode())
 record.update(version=version,checks=checks,status='candidate',transfer_verified=False)
 target=Path(shelf)/version
 if not target.exists():
  target.mkdir(parents=True)
  for k,v in files.items():(target/k).write_bytes(v)
  (target/'record.json').write_text(json.dumps(record,indent=2,ensure_ascii=False))
 return dict(accepted=True,version=version,checks=checks)
