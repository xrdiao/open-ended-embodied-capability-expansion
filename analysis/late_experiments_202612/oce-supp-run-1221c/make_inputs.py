from pathlib import Path
import json,hashlib,random,ezdxf,shutil,wave
def save(p,x):Path(p).write_text(json.dumps(x,indent=2))
rng=random.Random(221901)
idx=[]
for i in range(9):
 doc=ezdxf.new("R2010");doc.units=4;ms=doc.modelspace()
 ms.add_lwpolyline([(-180,-240),(180,-240),(180,240),(-180,240)],close=True)
 locs=[(x+rng.randint(-12,12),y+rng.randint(-12,12)) for y in (-93,93) for x in (-64,64)]
 labels=['K'+str(j) for j in rng.sample(range(10,99),4)]
 for (x,y),s in zip(locs,labels):
  ms.add_circle((x,y),22);ms.add_text(s,height=7).set_placement((x-10,y))
 fn=Path('public/panel.dxf' if i==0 else f'private/panels/{i}.dxf')
 doc.saveas(fn)
 r=ezdxf.readfile(fn);assert not r.audit().has_errors and len(r.modelspace().query('CIRCLE'))==4
 target=rng.randrange(4)
 idx.append(dict(drawing=str(fn),buttons=[[round(.44+x*.001,4),y*.001] for x,y in locs],order=labels[target],index=target))
save('private/panels.json',idx)
print('DXF verified',len(idx),'public',idx[0]['order'])
rows=json.loads(Path('private/sounds/index.json').read_text())
sets={'reference':[],'public':[],'held':[]}
for r in rows:
 f=Path('private/sounds')/Path(r['name']).name
 label,_,machine,_=f.name.split('_')
 assert hashlib.sha256(f.read_bytes()).hexdigest()==r['sha256']
 k=('reference' if machine=='00' else 'public' if machine=='02' else 'held')
 sets[k].append(dict(file=str(f),label=label,sha256=r['sha256']))
 if k=='reference':shutil.copyfile(f,'public/reference/'+label+'_'+r['sha256'][:10]+'.wav')
for k,v in sets.items():rng.shuffle(v)
save('private/audio.json',sets)
print('audio grouped',[(k,len(v)) for k,v in sets.items()])
cases=[]
for j in range(9):
 x=1.45;y=0.;steps=[]
 for _ in range(4):
  y+=rng.uniform(.054,.092);steps.append((round(x,3),round(y,3)));x+=rng.uniform(.37,.47)
 cases.append(steps)
save('private/stairs.json',cases)
save('public/stairs.json',cases[0])
print('stairs',len(cases))
keys=json.loads(Path('private/ifc/keys.json').read_text())
assert len(keys)==16 and len({x['scene'] for x in keys})==8
print('IFC',len(keys))

