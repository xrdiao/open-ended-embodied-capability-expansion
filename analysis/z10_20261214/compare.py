from pathlib import Path
import hashlib,json
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z10-20261214'
def get(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def manifest(folder):return {str(p.relative_to(folder)):sha(p) for p in sorted(folder.rglob('*')) if not p.is_symlink() and p.is_file()}
base=get(Z/'x.manifest.json')
assert base==manifest(R/'frozen-x')
plan=['FULL-supine','ZERO-h1','RAW-supine','RAW-h1','ZERO-supine','FULL-h1']
rows=[]
for event,case in zip(get(Z/'m.joined.json')['events'],plan,strict=True):
 d=R/'logs/m'/event['id']
 tr=get(d/'treatment.json');v=tr['variant'];s=tr['pose']
 assert v+'-'+s==case
 a=get(d/'evaluation.json');f=R/'eval/x'/str(int(s=='h1'))
 assert a['initial_sha256']==get(f/'evaluation.json')['initial_sha256']
 changed=sorted(k for k,h in tr['files'].items() if base[k]!=h)
 assert changed=={'FULL':[],'ZERO':['super_policy.py'],'RAW':['stand_up.py']}[v]
 assert all(sha(d/'work'/k)==h for k,h in tr['files'].items())
 row=dict(**tr,changed=changed,id=event['id'],rc=event['rc'],hashes={name:sha(d/name) for name in ['out','trace.npz','evaluation.json','req']})
 for field in ('initial_sha256','standing_span_s','task_status','max_height_m','command_rejects','accepted_low','end_stable','fell_back_after_success'):
  row[field]=a[field]
 rows.append(row)
 print(case,row['rc'],row['task_status'],round(row['standing_span_s'],3),row['accepted_low'],row['fell_back_after_success'])
(Z/'interventions.json').write_text(json.dumps(rows,indent=1))
