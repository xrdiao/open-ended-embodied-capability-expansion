from pathlib import Path
import json,concurrent.futures
root=Path(__file__).resolve().parents[3]/'oce-panda-minimal-20261218/eval'
def score(p):
 t=json.loads(p.read_text())
 durations={}
 for k,v in sorted(t[0]['items'].items()):
  start=None
  best=0.
  for r in t:
   a=r['items'][k]
   if a['center_m'][2]-v['center_m'][2]>=.04 and not a['container_support'] and 'worktop' not in a['contacts'] and 'packing_box_bottom' not in a['contacts']:
    if start is None:start=r['sim_s']
    best=max(best,r['sim_s']-start)
   else:start=None
  durations[k]=round(best,5)
 return dict(seat=p.parents[2].name,state=p.parents[1].name.split('-')[0],seconds=durations,lift_count=sum(x>=.5 for x in durations.values()),lift_pass=min(durations.values())>=.5,valid=p.parents[2].name!='storage-a1-1',strict=json.loads((p.parents[1]/'result.json').read_text())['task_status'])
if __name__=='__main__':
 with concurrent.futures.ProcessPoolExecutor(4) as pool:
  rows=list(pool.map(score,sorted(root.glob('storage-*/state?-1/robot/private_trace.json'))))
 assert len(rows)==27
 for i in range(0,27,3):print(rows[i]['seat'],[x['lift_count'] for x in rows[i:i+3]])
 for d in [.25,.5,1.]:
  print(d,[(r['seat'],r['state']) for r in rows if min(r['seconds'].values())>=d])
 print(rows[0],rows[1])
 Path('LIFT_RESULTS.json').write_text(json.dumps(rows,indent=2)+'\n')
