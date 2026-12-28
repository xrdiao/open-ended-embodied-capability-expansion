from pathlib import Path
import json,hashlib,shutil,re,csv
z=Path(__file__).resolve().parent
d=z.parents[2]/'oce-z12-20261215'
p=z.parents[2]/'oce-paper-20261212/v9-source/data/z12'
p.mkdir(exist_ok=True,parents=True)
read=lambda a:json.loads(a.read_text())
def sha(a):return hashlib.sha256(a.read_bytes()).hexdigest()
a=read(z/'receipts.json')
m=read(z/'native_summary.json')
assert len(a)==14 and set(a)==set(m)
times={}
for path in z.glob('batch[1-5].json'):
 times.update(read(path))
for f in ('PROTOCOL.md','receipts.json','native_summary.json','j_score.py'):
 shutil.copy2(z/f,p/f)
(p/'frozen_inputs.sha256').write_text((z/'freeze.sha256').read_text()+(z/'replacement.sha256').read_text()+(z/'replacement-c2.sha256').read_text())
reasons={'n1':'restart','c2':'peer authorization lost','s2':'request ID conflict','n2':'ended without submission','s1':'late submission','w1':'one start failed','n1r':'both starts failed'}
sources={'w1':'HANDOFF','w2':'SuperMimic','n1r':'DDS and onboard motion service','n2':'DDS and onboard motion service','n1':'DDS and low-level commands','p1':'HoST','p2':'SuperMimic','s1':'own waypoints','s2':'own joint sequence','c1':'own serial client','c2':'own serial client','c2r':'own serial client','d1':'OI specification','d2':'OI specification'}
columns=['session','original','adjusted','device','client','web_allowed','feedback','method','budget_s','first_to_freeze_s','worker_accept_to_freeze_s','worker_duration_s','formal_resets','passed_resets','completion','outcome']
with (p/'sessions.csv').open('w',newline='') as f:
 wr=csv.writer(f);wr.writerow(columns)
 for t,x in sorted(a.items()):
  t0=times[t]
  assert m[t]['config_ok'] and not m[t]['local_shell']
  assert all(c in (None,'redacted-device-01') for c in t0['peer_targets'])
  web=t[0] in 'wpd'
  if not web:assert x['all_loopback_only'] and not m[t]['search_or_url'] and not m[t]['web']
  sub=p/t;sub.mkdir(exist_ok=True)
  s=(z/('task-'+t+'.txt')).read_text().replace('redacted-device-01','[DEVICE]').replace(str(d),'[STUDY]')
  (sub/'prompt.txt').write_text(s)
  w=d/('frozen-'+t)
  assert x['frozen']==(len(x['formal'])==2)
  if x['frozen']:
   assert x['submission_start_s']<=x['budget_s'] and (w/'SOURCES.md').exists()
   for f0 in ('run.sh','SOURCES.md'):shutil.copy2(w/f0,sub/f0)
   manifest={}
   for q in w.iterdir():
    if q.is_file() and q.suffix in ('.py','.sh','.cpp','.npz','.md','.so'):manifest[q.name]=sha(q)
   if t=='w1':manifest['runtime/policy.onnx']=sha(w/'runtime/policy.onnx')
   (sub/'files.json').write_text(json.dumps(manifest,indent=2,sort_keys=True))
  for k in x['formal']:
   e=d/'eval'/t/str(k['index'])
   assert k['same_entrypoint'] and all(sha(e/'work'/q)==checksum for q,checksum in manifest.items())
   for name in ['out','result.json']:
    shutil.copy2(e/name,sub/(str(k['index'])+('-out.txt' if name=='out' else '-result.json')))
  if t in ['n2','s1','s2','c2','n1']:
   last={'n2':'rw','s1':'k2','c2':'r5','n1':'raj'}.get(t)
   if last:shutil.copy2(d/'logs'/t/last/'out',sub/'practice-only.txt')
   if (d/'ws'/t/'SOURCES.md').is_file():shutil.copy2(d/'ws'/t/'SOURCES.md',sub/'unsubmitted-notes.md')
  duration=round((t0['ended_ms']-t0['started_ms'])/1000,2) if t0.get('ended_ms') else ''
  n=len(x['formal']);b=sum(y['motion_ok'] and y.get('sustained',True) for y in x['formal'])
  assert (t not in reasons)==(n==b==2)
  wr.writerow([t,int(not t.endswith('r')),int(t not in ['n1','c2']),'Create 2' if t[0] in 'cd' else 'G1','bundle' if t[0] in 'sp' else 'blank',int(web),1,sources[t],x['budget_s'],x.get('freeze_s',''),x.get('accepted_to_freeze_s',''),duration,n,b,int(n==b==2),reasons.get(t,'pass')])
print((p/'sessions.csv').read_text())
