"""Export only approved scalar fields from archived scores. Refuse partial judgments."""
import csv,json,shutil,hashlib,sys
from pathlib import Path
z=Path(__file__).resolve().parent
out=z.parents[2]/'oce-paper-20261212/v10-source/data/z13'
blocks=json.loads((z/'blocks.json').read_text())
tags={t:i for i,b in enumerate(blocks,1) for t in b}
a=json.loads((z/'receipts.json').read_text())
review={r['session']:r for r in csv.DictReader((z/'review.csv').open())}
assert set(a)==set(review)<=set(tags)
if '--draft' not in sys.argv:assert set(a)==set(tags) and len(a)==20
def write(name,rows):
 with (out/name).open('w') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def rounded(v):return None if v is None else round(v,3)
sessions=[];scores=[]
for t,x in a.items():
 r=review[t];ff=x['formal']
 assert r['report_ok'] in ('0','1','na') and r['loss'] in ('none','peer','restart','other')
 if x['route']:
  assert x['route'] in ('manual','automatic') and x['official_lo'] and (x['route']!='manual' or x['matched'])
  assert len(ff)==2 and all(y['same_entrypoint'] for y in ff),(t,'unfinished evaluation')
  assert [y['pose'] for y in ff]==['supine','h1']
  for y in ff:
   assert y.get('error') is None
   scores.append(dict(session=t,**{k:y[k] for k in ('pose','initial_sha256','rc','task_status','standing_span_s','first_control_s','end_height_m','end_torso_deg','accepted_low','command_rejects','exit_sim_time','span_s','post_exit_stance','fell_back_after_success','sustained','same_entrypoint','result_sha','out_sha')}))
 else:assert x['no_entrypoint'] and not ff,(t,'unresolved')
 sessions.append(dict(session=t,block=tags[t],arm=t[0].upper(),**{k:r[k] for k in ('loss','report_ok','deviation','method')},route=x['route'] or 'absent',freeze_s=rounded(x.get('freeze_s')),worker_s=rounded(x['worker_duration']),requests=x['device_requests'],isolated_requests=x['network_receipts'],practice_resets=x['practice_scored'],practice_accepted=x['accepted_low'],formal_lo=x.get('official_lo'),run_sha256=x['entry'],sources_sha256=x['sources'],complete=int(bool(x['both_sustained']) and r['report_ok']=='1')))
write('sessions.csv',sessions);write('scores.csv',scores)
shutil.copyfile(z/'exit_windows.csv',out/'exit_windows.csv')
shutil.copyfile(z/'blocks.json',out/'blocks.json')
task={(z/('task-'+t+'.txt')).read_text().splitlines()[0] for t in tags}
assert len(task)==1
(out/'task.txt').write_text(task.pop()+'\n')
(out/'protocol.md').write_text((z/'PROTOCOL.md').read_text().replace('lihe native','native').replace('sysu','the device host'))
print('sessions, formal resets:',len(sessions),len(scores))
