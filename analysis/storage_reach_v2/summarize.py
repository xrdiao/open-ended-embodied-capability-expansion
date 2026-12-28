import json
from task_host import R,SCENES
def read(p): return json.loads(p.read_text())
old=R.parent/'oce-panda-minimal-20261218'
def metrics(d):
 a=read(d/'result.json')
 m={'status':a['task_status'],'rc':a['rc'],'strict':a.get('strict',False)}
 if a['complete']:
  l=read(d/'robot/storage_result.json')['lid_evaluation']
  m.update(items=sum(x['within_closed_volume_2mm_tolerance'] for x in l['contained_objects'].values()),closed=l['closed_stable_after_release'],sha=a['robot_result']['model_sha256'])
 return m
rows=[]
for p in sorted((old/'eval').glob('storage-*/state*-1/result.json')):
 d=p.parent
 n=R/'eval'/d.parent.name/d.name
 a=metrics(d)
 b=metrics(n) if (n/'result.json').exists() else None
 if b and 'sha' in b:
  assert b['sha']==read(SCENES/'INITIAL_STATES.json')['states'][d.name.split('-')[0]]['model_sha256']
 rows.append(dict(seat=d.parent.name,state=d.name,old=a,new=b))
assert len(rows)==27
out={}
for k in ('old','new'):
 v=[r[k] for r in rows if r[k]]
 out[k]=dict(done=len(v),passed=sum(x['status']=='PASS' for x in v),strict=sum(x['strict'] for x in v),infra=sum(x['status']=='INFRA' for x in v),contained=sum(x.get('items',0) for x in v),closed=sum(x.get('closed',False) for x in v))
print(out)
(R/'paired.json').write_text(json.dumps(dict(summary=out,rows=rows),indent=2))
