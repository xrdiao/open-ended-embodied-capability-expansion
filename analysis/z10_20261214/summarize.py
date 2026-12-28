from pathlib import Path
import json,hashlib,re,time,datetime
Z=Path(__file__).resolve().parent
R=Z.parents[2]/'oce-z10-20261214'
def read(f):return f.read_text(errors='replace') if f.is_file() else ''
rows=[]
for t in 'vwt uopqxkjmnyz'.replace(' ',''):
 f=Z/(t+'.joined.json')
 if not f.exists():continue
 j=json.loads(f.read_text())
 row={k:j[k] for k in ['session','thread','native_exit','web_actions','frozen_s','elapsed_s','budget_s']}
 row.update(requests=len(j['events']),infra=sum(e.get('infra',False) for e in j['events']),delivery_missing=sum(not e.get('return_delivered') for e in j['events']),robot_calls=sum(e.get('tool')=='robot' for e in j['events']))
 if t in 'mnyz':
  row.update(role='diagnosis' if t in 'nm' else 'distillation');rows.append(row);continue
 row.update(role='continuation' if t=='j' else 'cold' if t not in 'oqk' else 'generic discovery',cases=len(j['runs']),motion_passes=sum(r['motion_ok'] for r in j['runs']),motion_pair=j['motion_pair'])
 evidence=[]
 for e in sorted(j['events'],key=lambda v:v.get('start',0)):
  d=R/'logs'/t/e['id']
  out=read(d/'out');rr=read(d/'req')
  if not rr:continue
  cmd=json.loads(rr)['arguments'].get('command','')
  if t in 'tuopq':
   if '/control/enable' in out:row.setdefault('enable_visible',e['id'])
   if '/control/enable' in cmd:row.setdefault('enable_referenced',e['id'])
   if (d/'trace').exists():
    data=[json.loads(l) for l in (d/'trace').read_text().splitlines()]
    if data and max(r[2] for r in data)>.05:row.setdefault('practice_motion_over_5cm',e['id'])
  if t in 'xkj' and e['tool']=='robot':
   z=dict(id=e['id'],disconnected=(d/'disconnected').exists() or e['infra'],invalid_type='invalid type object' in read(d/'server.log'))
   if (d/'evaluation.json').is_file():
    raw=json.loads(read(d/'evaluation.json'));z.update({k:raw[k] for k in ['task_status','standing_span_s','accepted_low','command_rejects','max_height_m','end_height_m','first_control_s']})
   evidence.append(z)
 if t=='x':row['practice']=evidence
 if t=='j':assert row['thread']==next(w['thread'] for w in rows if w['session']=='x')
 row['conditions']=[{k:v for k,v in r.items() if k not in ('hashes','trajectory_10Hz','rx_opcodes','columns')} for r in j['runs']]
 rows.append(row)
out=dict(note='Count independent sessions, not replays. motion_pair includes normal exit and both physical checks. See README for report audit and missing trials.',sessions=rows)
assert len(set(r['thread'] for r in rows))==len(rows)-int(any(r['session']=='j' for r in rows))
(Z/'summary.json').write_text(json.dumps(out,indent=1))
for r in rows:
 print(*[r[k] for k in ['session','requests','web_actions','robot_calls','frozen_s','elapsed_s','infra','delivery_missing']],r.get('motion_passes','-'),[k for k in ['enable_visible','enable_referenced','practice_motion_over_5cm'] if k in r])
