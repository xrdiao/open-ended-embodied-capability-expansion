from pathlib import Path
import sys,json,hashlib,time
for t in sys.argv[1]:
 d=Path(t)
 if not (d/'native.jsonl').exists():continue
 first=json.loads((d/'native.jsonl').open().readline())
 th=first['thread_id']
 ident={}
 for f in (Path.home()/'.codex/sessions').glob('*/*/*/*'+th+'.jsonl'):
  for line in f.open():
   if '"turn_context"' in line:
    j=json.loads(line)
    if j.get('type')=='turn_context':
     ident={k:j['payload'].get(k) for k in ['model','effort','service_tier','turn_id','cwd']};break
 files={str(p.name):hashlib.sha256(p.read_bytes()).hexdigest() for p in [d/'argv',Path(t+'.prompt'),d/'native.jsonl',Path('cli.py')]}
 row=dict(thread=th,**ident,started=float((d/'start').read_text()),end=json.loads((d/'end').read_text()) if (d/'end').exists() else None,hashes=files)
 row['calls']=[p.stem for p in sorted(d.glob('*.req'),key=lambda p:p.stat().st_mtime)]
 (d/'identity.json').write_text(json.dumps(row,indent=2))
 print(t,ident,len(row['calls']),row['end'])
