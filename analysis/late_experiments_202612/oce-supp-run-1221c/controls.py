from harness import *
from resources import fetch
from pathlib import Path
import csv
rows=list(csv.DictReader(open('DISPATCH.csv',encoding='utf-8-sig')))
assert len(rows)==42 and len({r['ID'] for r in rows})==42
assert sum(r['开发上限分钟']=='0' for r in rows)==6
for r in rows:
 for k in ['继承自','重放程序']:
  if r[k]:assert next(x for x in rows if x['ID']==r[k])['阶段']<r['阶段']
print('dispatch integrity OK')
stub="""import json,sys,os
d=json.loads(input())
assert 0.0==d['t']
print(json.dumps({'torque':[0]*len(d['bounds'])}))
d=json.loads(input())
assert .02==d['t']
print(json.dumps({'done':{}}))
"""
p=Path(tempfile.mkdtemp(dir='checks',prefix='controls-'))
for t in ('system','stairs'):
 r=evaluate(t,0 if t=='stairs' else -1,stub,p/t)
 assert r['steps']==1 and r['status']=='done',r
 print(t,'torque channel OK')
for k,cmd in enumerate(['{"velocity":[1,2]}','{"velocity":[1.2,0,0]}','{"velocity":[NaN,0,0]}']):
 r=evaluate('system',-1,'input();print('+repr(cmd)+')',p/str(k))
 assert not r['success'] and r['status'].startswith('ValueError'),r
print('wire negative checks OK')
z=Device('go2')
for i in range(3):
 z.step({'velocity':[0.,0.,0.]})
 z.photo().save(p/f'frame{i}.png')
subprocess.run(['ffmpeg','-nostdin','-loglevel','error','-framerate','5','-i',str(p/'frame%d.png'),'-pix_fmt','yuv420p',str(p/'test.mp4')],check=True)
print('video',p,(p/'test.mp4').stat().st_size)
assert (p/'test.mp4').stat().st_size>1000
with tempfile.TemporaryDirectory() as w:
 d=Path(w)
 src="""import sys,json,importlib.util as u
a=json.loads(input())
assert u.find_spec("ifcopenshell") is not None
import ifcopenshell
assert len(ifcopenshell.open("plant.ifc").by_type("IfcPump"))==2
import prior
print(json.dumps({'done':{'test':prior.VALUE}}))"""
 a=evaluate('system',-1,src,p/'base',prior='VALUE=45')
 assert a['status']!='done'
 b=evaluate('system',-1,src,p/'plug',extra=Path('../oce-shared-expertise-1221/setup/catalog'),prior='VALUE=45')
 assert b['reported']=={'test':45},b
 c=evaluate('system',-1,src,p/'drop',extra=Path('../oce-shared-expertise-1221/setup/catalog'))
 assert c['status']!='done'
 print('isolated package and predecessor controls OK')

