from pathlib import Path
import sys,json,hashlib,time
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for t in sys.argv[1]:
 d=Path(t)
 if not (d/'end').exists():continue
 raw=d/'native.jsonl'
 events=[json.loads(l) for l in raw.open() if l.strip()]
 th=events[0]['thread_id']
 ident={}
 for f in (Path.home()/'.codex/sessions').glob('*/*/*/*'+th+'.jsonl'):
  for line in f.open():
   if '"turn_context"' in line:
    j=json.loads(line)
    if j.get('type')=='turn_context':
     ident={k:j['payload'].get(k) for k in ['model','effort','service_tier','turn_id','cwd']}
     if t!='j':break
 argv=json.loads((d/'argv').read_text())
 cli=Path('cli_j.py' if t=='j' else 'cli_g.py' if t in 'xk' else 'cli.py')
 rec=dict(thread=th,**ident,started=float((d/'start').read_text()),end=json.loads((d/'end').read_text()),hashes={p.name:sha(p) for p in [raw,d/'argv',Path(t+'.prompt'),cli]},requested=[s for s in argv if 'model_reasoning_effort' in s or 'service_tier' in s or 'web_search=' in s],calls=[],search=[],messages=[],usage=[])
 for e in events:
  if e['type']=='turn.completed':rec['usage'].append(e['usage'])
  if e['type']!='item.completed': continue
  m=e['item']
  if m['type']=='agent_message':rec['messages'].append(m['text'])
  if m['type']=='web_search':rec['search'].append(dict(query=m.get('query'),action=m.get('action',{}).get('type'),domains=sorted(set(r['domain'] for r in m.get('results',[]) if r.get('domain')))))
 for p in sorted(d.glob('*.req'),key=lambda p:p.stat().st_mtime):
  f=p.with_suffix('.res'); rec['calls'].append([p.stem,sha(p),sha(f) if f.exists() else None])
 (d/'audit.json').write_text(json.dumps(rec,indent=1,ensure_ascii=False))
 print(t,len(rec['calls']),len(rec['search']),ident,rec['end'])
