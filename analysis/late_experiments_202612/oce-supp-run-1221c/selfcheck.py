from harness import *
base=Path(tempfile.mkdtemp(dir='checks',prefix='selftest-'));print(base,flush=True)
stub="""import json,os,sys,socket,numpy as np,importlib.util as iu
assert not any(os.path.exists(x) for x in ('/home','/work/private','/proc/1/root/home','/work/harness.py','/work/../assets','/work/.codex'))
assert not any(iu.find_spec(m) for m in ('ifcopenshell','ezdxf','onnxruntime','mujoco'))
assert set(x[1] for x in socket.if_nameindex())<= {'lo'}
try:open('/work/test','wb')
except PermissionError:pass
except OSError:pass
else:raise AssertionError('writable')
for line in sys.stdin:
 d=json.loads(line)
 n=round(d['t']*50)
 if n==0:
  if 'order' in d:assert os.path.exists('panel.dxf') or os.path.exists('plant.ifc')
  audio='station' in d
  if audio:assert len(os.listdir('reference'))==12 and 'pcm' not in d
 if 'pcm' in d:
  assert len(d['pcm'])==426668
  print(json.dumps({'done':{}}));break
 if n>=(290 if audio else 25):
  print(json.dumps({'done':{}}));break
 print(json.dumps({'control':[.04,0,0,-1.57079,0,1.57079,-.7853,235]} if len(d['q'])==9 else {'velocity':[.36,0,0]}))
"""
for task in ['system','stairs','panel','sound','valve','repeat']:
 r=evaluate(task,0 if task in ['stairs','panel'] else -1,stub,base/task,prior='pass' if task=='repeat' else None)
 print(task,r,(base/task/'stderr').read_text()[-450:],flush=True)
 assert r['status']=='done' and not r['success']
 if task=='sound':assert r['recorded']
for k in ('panel','stairs','system','valve','sound','repeat'):
 c=dict(side=1,tag='a',temp={1:70,-1:62},index=1,sound=dict(label='normal'))
 for safe in [True,False]:
  for ok in [True,False]:
   r=score(k,c,[1,-1] if k=='repeat' else [1],ok,dict(tag='a',readings=[70,62] if k=='repeat' else [70],label='normal'),{1},set() if safe else {'collision'},True)
   assert r['success']==(ok and safe)
print('24 scoring checks passed')
for invalid in [[1,2],[True,2,3],[float('nan'),2,0]]:
 try:vec(invalid,3);raise AssertionError
 except ValueError:pass
print('input validation passed')
z=Device('panda')
for _ in range(15):
 z.d.qfrc_applied[9]=5.
 z.step(dict(control=z.d.ctrl.tolist()))
print('panel fixture travel',z.d.qpos[9:],z.events)
assert z.d.qpos[9]>.006 and z.d.qpos[10]<.003
assert not z.events and not z.press
for task in ('system','valve','repeat'):
 for temp in (69,70):
  c=dict(tag='AA',side=-1,temp={-1:temp,1:66})
  seq=[-1,1] if task=='repeat' and temp>=70 else [-1]
  a=dict(tag='AA',readings=[c['temp'][i] for i in seq])
  def passes(s,r):return score(task,c,s,True,r,set(),set(),False)['success']
  assert passes(seq,a) and not passes(seq+[1],a) and not passes(seq,dict(a,tag='XX')) and not passes(seq,dict(a,readings=[]))
print('pump boundary and attribution checks OK')
for k in ['go2','panda','g1']:
 z=Device(k)
 for i in range(50):
  z.step({'control':z.d.ctrl.tolist()} if k=='panda' else {'velocity':[.2,0,0]})
 assert not z.events,(k,z.events)
 z.photo().save(base/(k+'.png'))
 print(k,z.d.qpos[:3])
print('OK')
