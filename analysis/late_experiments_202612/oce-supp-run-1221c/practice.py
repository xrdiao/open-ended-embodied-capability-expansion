from harness import *
import hashlib
base=Path('practice')
for t,n in [('system',4),('valve',4),('repeat',4),('stairs',3),('panel',3),('sound',12)]:
 keys=[]
 for i in range(1,n+1):
  w=base/t/str(i);w.mkdir(parents=True,exist_ok=True)
  c,z,a=setup(t,-i,w);a.update(z.state())
  (w/'initial.json').write_text(json.dumps(a))
  if t=='repeat':keys.append((c['side'],c['temp'][c['side']]>=70))
  if t=='sound':assert c['sound'] not in read('private/audio.json')['held']
 if t=='repeat':assert len(set(keys))==4
 print(t,n,keys,flush=True)
for path in Path('private/ifc').glob('*.ifc'):
 assert all(path.read_bytes()!=p.read_bytes() for p in Path('practice/system').glob('*/plant.ifc'))
print('OK')
