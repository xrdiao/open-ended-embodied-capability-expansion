from pathlib import Path
import json,hashlib,random,ezdxf,shutil,wave
def save(p,x):Path(p).write_text(json.dumps(x,indent=2))
rng=random.Random(3216533)
idx=[json.loads(Path('private/panels.json').read_text())[0]]
for i in range(1,3):
 doc=ezdxf.new("R2010");doc.units=4;ms=doc.modelspace()
 ms.add_lwpolyline([(-180,-240),(180,-240),(180,240),(-180,240)],close=True)
 locs=[(x+rng.randint(-12,12),y+rng.randint(-12,12)) for y in (-93,93) for x in (-64,64)]
 labels=['K'+str(j) for j in rng.sample(range(10,99),4)]
 for (x,y),s in zip(locs,labels):
  ms.add_circle((x,y),22);ms.add_text(s,height=7).set_placement((x-10,y))
 fn=Path('public/panel.dxf' if i==0 else f'public/new/{i}.dxf')
 doc.saveas(fn)
 r=ezdxf.readfile(fn);assert not r.audit().has_errors and len(r.modelspace().query('CIRCLE'))==4
 target=rng.randrange(4)
 idx.append(dict(drawing=str(fn),buttons=[[round(.44+x*.001,4),y*.001] for x,y in locs],order=labels[target],index=target))
save('public/new/panels.json',idx)

save("public/new/stairs.json",[json.loads(Path("public/stairs.json").read_text()),[[1.4,.052],[1.84,.12],[2.25,.18],[2.67,.25]],[[1.48,.085],[1.86,.166],[2.25,.239],[2.63,.328]]])
print('public layouts',len(idx))
